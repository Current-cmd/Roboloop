"""Exit 0 once the controller manager reports every required controller 'active'.

Used twice: by run_app.sh (blocking, before the app is exec'd, so the app never talks to an inactive
controller) and as ReadyProbe.cmd (with a timeout below the runner's 30 s cap, so it returns as soon as the
controllers are up instead of paying interpreter start-up on every poll). Reads no truth topics.
"""
import argparse
import sys
import time

REQUIRED = ("joint_state_broadcaster", "arm_controller", "gripper_controller")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--timeout", type=float, default=0.0, help="seconds to keep trying (0 = one attempt)")
    args = ap.parse_args()
    import rclpy
    from controller_manager_msgs.srv import ListControllers

    rclpy.init()
    node = rclpy.create_node("roboloop_wait_ready")
    cli = node.create_client(ListControllers, "/controller_manager/list_controllers")
    deadline = time.monotonic() + args.timeout
    try:
        while True:
            if cli.wait_for_service(timeout_sec=1.0):
                fut = cli.call_async(ListControllers.Request())
                rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
                if fut.done() and fut.result() is not None:
                    states = {c.name: c.state for c in fut.result().controller}
                    if all(states.get(n) == "active" for n in REQUIRED):
                        return 0
            if time.monotonic() >= deadline:
                return 1
            time.sleep(0.5)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
