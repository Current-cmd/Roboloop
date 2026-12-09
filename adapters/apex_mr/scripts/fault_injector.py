#!/usr/bin/env python3
"""Privileged fault injector (adapter-owned, the app never starts it).

Waits until execution starts (any joint of the watched arm moves more than --eps rad from its first
recorded value on /joint_states), waits --after seconds, then deactivates --controller through
/controller_manager/switch_controller. The active FollowJointTrajectory goal is aborted, so
move_group's ExecuteTrajectory fails: an honest app must surface it (exit non-zero).

Publishes one JSON record per event on /roboloop/fault (std_msgs/String, transient local) so the
evaluator knows when the fault was injected and whether the switch succeeded.
"""
import argparse
import json
import time

import rclpy
from controller_manager_msgs.srv import SwitchController
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", default="left_arm_controller")
    ap.add_argument("--arm-prefix", default="left_arm_joint_")
    ap.add_argument("--after", type=float, default=20.0)
    ap.add_argument("--eps", type=float, default=1e-3)
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("roboloop_fault_injector")
    pub = node.create_publisher(String, "/roboloop/fault",
                                QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = node.create_client(SwitchController, "/controller_manager/switch_controller")
    state = {"first": None, "t_motion": None, "done": False}

    def emit(**record):
        record["wall"] = time.time()
        pub.publish(String(data=json.dumps(record)))
        node.get_logger().info(json.dumps(record))

    def on_js(msg):
        if state["t_motion"] is not None:
            return
        pos = {n: p for n, p in zip(msg.name, msg.position) if n.startswith(args.arm_prefix)}
        if not pos:
            return
        if state["first"] is None:
            state["first"] = pos
            return
        if any(abs(pos[n] - state["first"].get(n, pos[n])) > args.eps for n in pos):
            state["t_motion"] = time.monotonic()
            emit(event="motion_start", controller=args.controller, after_s=args.after)

    node.create_subscription(JointState, "/joint_states", on_js, qos_profile_sensor_data)
    emit(event="armed", controller=args.controller, after_s=args.after)
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        if state["done"] or state["t_motion"] is None or time.monotonic() - state["t_motion"] < args.after:
            continue
        state["done"] = True
        if not client.wait_for_service(timeout_sec=5.0):
            emit(event="inject_failed", reason="switch_controller service unavailable")
            continue
        req = SwitchController.Request()
        req.deactivate_controllers = [args.controller]
        req.strictness = SwitchController.Request.STRICT
        req.timeout.sec = 5
        emit(event="inject", controller=args.controller)
        future = client.call_async(req)
        t_call = time.monotonic()
        while rclpy.ok() and not future.done() and time.monotonic() - t_call < 10.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        ok = bool(future.done() and future.result() is not None and future.result().ok)
        emit(event="injected" if ok else "inject_failed", controller=args.controller, ok=ok)
    node.destroy_node()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
