"""Live episode monitor, run by the runner as a subprocess inside the episode's ROS domain.

Prints JSON lines on stdout:
  {"event": "ready", "t": <monotonic>}          every ready topic has published once
  {"event": "stall", "t": ..., "idle_s": ...}   progress signal unchanged for stall_s after ready
Exits when killed. Kept separate from the runner so rclpy state never leaks between episodes.
"""
from __future__ import annotations

import argparse
import json
import sys
import time


def field_value(msg, path: str | None):
    if not path:
        return None
    value = msg
    for part in path.split("."):
        value = getattr(value, part)
    if hasattr(value, "tolist"):
        value = value.tolist()
    if isinstance(value, (list, tuple, bytes, bytearray, memoryview)):
        value = tuple(value)
    return repr(value)


def emit(**event) -> None:
    sys.stdout.write(json.dumps(event) + "\n")
    sys.stdout.flush()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ready", nargs="*", default=[])
    ap.add_argument("--progress")
    ap.add_argument("--field")
    ap.add_argument("--stall", type=float, default=30.0)
    args = ap.parse_args(argv)

    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message

    rclpy.init()
    node = rclpy.create_node("roboloop_monitor")
    pending = set(args.ready)
    subs: dict[str, object] = {}
    state = {"ready": not pending, "last_change": None, "last_value": object(), "stalled": False}

    def on_msg(topic: str, msg) -> None:
        pending.discard(topic)
        if topic == args.progress and state["ready"]:
            value = field_value(msg, args.field)
            if args.field is None or value != state["last_value"]:
                state["last_change"] = time.monotonic()
                state["last_value"] = value

    def subscribe_new() -> None:
        wanted = set(pending) | ({args.progress} if args.progress else set())
        for name, types in node.get_topic_names_and_types():
            if name not in wanted or name in subs or not types:
                continue
            infos = node.get_publishers_info_by_topic(name)
            latched = infos and all(i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for i in infos)
            qos = QoSProfile(depth=10)
            if latched:
                qos.reliability, qos.durability = ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL
            else:
                qos.reliability, qos.durability = ReliabilityPolicy.BEST_EFFORT, DurabilityPolicy.VOLATILE
            subs[name] = node.create_subscription(get_message(types[0]), name, lambda m, n=name: on_msg(n, m), qos)

    if state["ready"]:
        emit(event="ready", t=time.monotonic())
        state["last_change"] = time.monotonic()
    last_scan = 0.0
    try:
        while rclpy.ok():
            now = time.monotonic()
            if now - last_scan > 0.5:
                subscribe_new()
                last_scan = now
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if not state["ready"] and not pending:
                state["ready"] = True
                state["last_change"] = now
                emit(event="ready", t=now)
            if (state["ready"] and args.progress and not state["stalled"]
                    and now - state["last_change"] > args.stall):
                state["stalled"] = True
                emit(event="stall", t=now, idle_s=round(now - state["last_change"], 3))
    except KeyboardInterrupt:  # the runner SIGINTs the group at teardown
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
