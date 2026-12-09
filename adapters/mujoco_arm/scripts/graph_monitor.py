"""Privileged ROS graph monitor for adapters/mujoco_arm (started by the adapter, not by the app).

Every --period seconds (wall) it writes one JSON line to --out:
    {"ns": <time.time_ns()>, "pubs": {topic: ["/ns/node", ...]}, "subs": {topic: ["/ns/node", ...]},
     "forbidden_services": ["/x/set_pause", ...]}
The scorer (graph_integrity) maps "ns" onto episode time with episode.json start_ns and requires exactly one
publisher on every watched topic for the whole episode, no subscriber on a --sub-topic other than the
recorder / Roboloop monitors, and none of the world-control services. It reads no
truth content and publishes nothing.

    graph_monitor.py --out <work>/private/graph.jsonl --topic /clock --topic ... [--service-suffix set_pause ...]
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
    ap.add_argument("--sub-topic", action="append", default=[])
    ap.add_argument("--service-suffix", action="append", default=[])
    ap.add_argument("--period", type=float, default=0.25)
    args = ap.parse_args()

    import rclpy
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=false"])
    node = rclpy.create_node("roboloop_graph_monitor", start_parameter_services=False)
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    suffixes = tuple("/" + s.lstrip("/") for s in args.service_suffix)
    try:
        with open(args.out, "a", buffering=1) as f:
            while not stop:
                rclpy.spin_once(node, timeout_sec=0.0)
                pubs = {}
                for topic in args.topic:
                    infos = node.get_publishers_info_by_topic(topic)
                    pubs[topic] = sorted(f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in infos)
                subs = {}
                for topic in args.sub_topic:
                    infos = node.get_subscriptions_info_by_topic(topic)
                    subs[topic] = sorted(f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in infos)
                services = sorted(n for n, _ in node.get_service_names_and_types() if n.endswith(suffixes))
                f.write(json.dumps({"ns": time.time_ns(), "pubs": pubs, "subs": subs, "forbidden_services": services}) + "\n")
                end = time.monotonic() + args.period
                while not stop and time.monotonic() < end:
                    time.sleep(0.02)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
