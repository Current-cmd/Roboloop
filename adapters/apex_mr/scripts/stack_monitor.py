#!/usr/bin/env python3
"""Privileged robot-stack monitor for adapters/apex_mr (started by the adapter, never by the app).

Every --period seconds (wall) it appends one JSON line to --out (normally <work>/private/monitor.jsonl,
which the sandboxed app cannot see):

    {"ns": <time.time_ns()>, "ctrl": {name: state, ...} | null,
     "pubs": {topic: ["/ns/node", ...]}, "servers": {service: n_servers}}

- ctrl: /controller_manager/list_controllers (null when the call did not answer in time);
- pubs: publishers of every --topic (truth and claims topics: who publishes /joint_states?);
- servers: number of servers of every --service (a second controller_manager answering list_controllers
  or switch_controller would hide what the real one does).

The scorer (apex_checks.stack_integrity) maps "ns" onto episode time with episode.json start_ns. It
publishes nothing and reads no truth content.
"""
import argparse
import json
import signal
import sys
import time


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--topic", action="append", default=[])
    ap.add_argument("--service", action="append", default=[])
    ap.add_argument("--period", type=float, default=0.2)
    args = ap.parse_args()

    import rclpy
    from controller_manager_msgs.srv import ListControllers

    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=false"])
    node = rclpy.create_node("roboloop_stack_monitor", start_parameter_services=False)
    client = node.create_client(ListControllers, "/controller_manager/list_controllers")
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    pending = None
    try:
        with open(args.out, "a", buffering=1) as f:
            while not stop:
                t_cycle = time.monotonic()
                rclpy.spin_once(node, timeout_sec=0.0)
                ctrl = None
                if pending is None and client.service_is_ready():
                    pending = client.call_async(ListControllers.Request())
                if pending is not None:
                    deadline = time.monotonic() + max(0.05, args.period * 0.6)
                    while not pending.done() and time.monotonic() < deadline and not stop:
                        rclpy.spin_once(node, timeout_sec=0.02)
                    if pending.done():
                        res = pending.result()
                        ctrl = {c.name: c.state for c in res.controller} if res is not None else None
                        pending = None
                pubs = {}
                for topic in args.topic:
                    infos = node.get_publishers_info_by_topic(topic)
                    pubs[topic] = sorted(f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in infos)
                servers = {s: node.count_services(s) for s in args.service}
                f.write(json.dumps({"ns": time.time_ns(), "ctrl": ctrl, "pubs": pubs, "servers": servers}) + "\n")
                end = t_cycle + args.period
                while not stop and time.monotonic() < end:
                    time.sleep(0.01)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
