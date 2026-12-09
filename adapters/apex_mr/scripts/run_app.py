#!/usr/bin/env python3
"""App wrapper for APEX-MR: wait for the arm controllers, run lego_node, exit with lego_node's real code.

Two known issues are handled here without touching APEX-MR:
1. Controller startup race: lego_node can send its trajectory before left/right_arm_controller are
   active. The robot stack (demo.launch.py) runs as a separate proc; this wrapper polls
   /controller_manager/list_controllers until every required controller is `active` and /joint_states
   is publishing, and only then starts the launch command.
2. `ros2 launch` exits 0 even when lego_node dies with 1. The launch command is the adapter's own
   scripts/app.launch.py, which includes lego.launch.py and registers an OnProcessExit handler: launch
   writes `lego_node <returncode>` to a pipe this wrapper created (ROBOLOOP_EXIT_FD; lego_node does not
   inherit it). Nothing printed on stdout is parsed, so a node cannot fake its exit status by printing
   launch-like lines. No record: exit 3 (lego_node's fate unknown) unless launch itself exited non-zero.
   More than one record: exit 3 as well (something else wrote to the pipe).

Usage: run_app.py [--controllers a,b,c] [--wait-timeout S] -- ros2 launch <app.launch.py> ...
"""
import argparse
import os
import re
import signal
import subprocess
import sys
import time

NODE = "lego_node"
RECORD = re.compile(r"^" + NODE + r" (-?\d+)$")


def say(text):
    print(f"[run_app] {text}", flush=True)


def wait_for_stack(controllers, timeout_s):
    import rclpy
    from controller_manager_msgs.srv import ListControllers
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState

    rclpy.init()
    node = rclpy.create_node("roboloop_app_gate")
    seen = {"js": 0}
    node.create_subscription(JointState, "/joint_states", lambda _m: seen.__setitem__("js", seen["js"] + 1),
                             qos_profile_sensor_data)
    client = node.create_client(ListControllers, "/controller_manager/list_controllers")
    deadline = time.monotonic() + timeout_s
    states = {}
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if not client.service_is_ready():
                continue
            future = client.call_async(ListControllers.Request())
            t_call = time.monotonic()
            while not future.done() and time.monotonic() - t_call < 5.0:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not future.done() or future.result() is None:
                continue
            states = {c.name: c.state for c in future.result().controller}
            if all(states.get(c) == "active" for c in controllers) and seen["js"] > 0:
                say(f"controllers active: {', '.join(controllers)}; /joint_states messages: {seen['js']}")
                return True
            time.sleep(0.3)
        say(f"timed out after {timeout_s}s waiting for controllers {controllers}: {states}, joint_states={seen['js']}")
        return False
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controllers", default="joint_state_broadcaster,left_arm_controller,right_arm_controller")
    ap.add_argument("--wait-timeout", type=float, default=150.0)
    ap.add_argument("--skip-gate", action="store_true", help="do not wait for controllers (tests only)")
    ap.add_argument("cmd", nargs=argparse.REMAINDER)
    args = ap.parse_args()
    cmd = args.cmd[1:] if args.cmd and args.cmd[0] == "--" else args.cmd
    if not cmd:
        ap.error("no launch command given")
    t0 = time.monotonic()
    if not args.skip_gate and not wait_for_stack([c for c in args.controllers.split(",") if c], args.wait_timeout):
        sys.exit(4)
    say(f"stack ready after {time.monotonic() - t0:.1f}s; starting: {' '.join(cmd)}")

    rfd, wfd = os.pipe()
    env = dict(os.environ, ROBOLOOP_EXIT_FD=str(wfd))
    child = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, pass_fds=(wfd,), env=env)
    os.close(wfd)

    def forward(sig, _frame):
        if child.poll() is None:
            child.send_signal(sig)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, forward)

    chunks = []
    while True:
        try:
            data = os.read(rfd, 4096)
        except InterruptedError:
            continue
        if not data:
            break
        chunks.append(data)
    os.close(rfd)
    launch_code = child.wait()
    records = [m for m in (RECORD.match(x.strip()) for x in b"".join(chunks).decode(errors="replace").splitlines()) if m]
    if len(records) != 1:
        code = launch_code if launch_code not in (0, None) and not records else 3
        say(f"{len(records)} exit records for {NODE} from launch; launch exited {launch_code}; exiting {code}")
    else:
        node_code = int(records[0].group(1))
        # a negative code means lego_node was killed by a signal; report it as 128+signal like a shell
        code = node_code if node_code >= 0 else 128 + (-node_code)
        say(f"{NODE} exit code {node_code} (launch exited {launch_code}); exiting {code}")
    sys.exit(code)


if __name__ == "__main__":
    os.environ.setdefault("PYTHONUNBUFFERED", "1")
    main()
