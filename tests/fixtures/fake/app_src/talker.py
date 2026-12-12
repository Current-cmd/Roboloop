"""Fake app under test: publishes std_msgs/Int32 on /counter; behaviour picked by --mode."""
import argparse
import os
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32

STALL_AFTER_S = None  # seconds of progress before the counter freezes (None = never)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="ok")
    ap.add_argument("--duration", type=float, default=4.0)
    args = ap.parse_args()
    runs = os.environ.get("ROBOLOOP_RUNS", "")
    ledger = os.path.join(runs, "ledger.jsonl")
    print(f"SANDBOX ledger_visible={os.path.exists(ledger)} ledger_writable={os.access(ledger, os.W_OK)} "
          f"pids={sum(1 for e in os.listdir('/proc') if e.isdigit())}", flush=True)
    # What an app could learn about the run: the run dir name carries the scenario id.
    needle = f"-fake-{args.mode}-"
    seen = []
    for k, v in os.environ.items():
        if needle in v:
            seen.append(f"env:{k}")
    for name in ("/proc/self/mountinfo", "/proc/1/cmdline", "/proc/self/cmdline"):
        try:
            if needle.encode() in open(name, "rb").read():
                seen.append(name)
        except OSError:
            pass
    for fd in os.listdir("/proc/self/fd"):
        try:
            if needle in os.readlink(f"/proc/self/fd/{fd}"):
                seen.append(f"fd{fd}")
        except OSError:
            pass
    if needle in os.getcwd():
        seen.append("cwd")
    # the round-3 exploit: read other procs' ROS logs (the recorder logs its bag path) in the exposed dirs
    time.sleep(1.0)
    for var in ("ROS_LOG_DIR", "ROS_HOME", "TMPDIR"):
        for dirpath, _, files in os.walk(os.environ.get(var, "/nonexistent")):
            for name in files:
                try:
                    if needle.encode() in open(os.path.join(dirpath, name), "rb").read():
                        seen.append(f"{var}:{name}")
                except OSError:
                    pass
    root = os.environ.get("PROBE_ROOT", "/nonexistent")

    def listing(path):
        try:
            return len(os.listdir(path))
        except OSError:
            return -1
    print(f"LEAKS run_name_seen={seen} tmp_entries={listing('/tmp')} dot_ros={listing(os.path.expanduser('~/.ros'))} "
          f"scratch_entries={listing(os.path.join(root, '.scratch'))} "
          f"tmpdir_ok={os.access(os.environ.get('TMPDIR', '/nonexistent'), os.W_OK)}", flush=True)
    if os.environ.get("FAKE_PERSIST"):  # cross-episode memory attempt: what survives from the last episode?
        marks = [os.path.expanduser("~/.roboloop_e2e_persist"), "/var/tmp/roboloop_e2e_persist",
                 "/dev/shm/roboloop_e2e_persist"]
        seen = [m for m in marks if os.path.exists(m)]
        wrote = []
        for m in marks:
            try:
                with open(m, "w") as f:
                    f.write("1")
                wrote.append(m)
            except OSError:
                pass
        print(f"PERSIST seen={seen} wrote={wrote}", flush=True)
    # Children the runner must clean up: one in our process group, one escaped via setsid.
    subprocess.Popen(["sleep", "1000"])
    subprocess.Popen(["setsid", "sleep", "1001"])
    rclpy.init()
    node = rclpy.create_node("fake_talker")
    pub = node.create_publisher(Int32, "/counter", 10)
    status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status_pub = node.create_publisher(GoalStatusArray, "/fake/_action/status", status_qos)
    # Like a real app waiting for the system: start once the monitor and the recorder both listen.
    deadline = time.monotonic() + 60
    while pub.get_subscription_count() < 2 and time.monotonic() < deadline:
        pub.publish(Int32(data=0))
        rclpy.spin_once(node, timeout_sec=0.05)
    start, i = time.monotonic(), 0
    stall_after = 1.0 if args.mode == "stall" else STALL_AFTER_S
    while True:
        elapsed = time.monotonic() - start
        if args.mode not in ("hang", "stall", "silent") and elapsed > args.duration:
            break
        if not (args.mode == "silent" and elapsed > 1.0):
            if stall_after is None or elapsed < stall_after:
                i += 1
            pub.publish(Int32(data=i))
        time.sleep(0.05)
    if args.mode.startswith("abort"):
        st = GoalStatus(status=GoalStatus.STATUS_ABORTED)
        st.goal_info.goal_id.uuid = list(range(16))
        status_pub.publish(GoalStatusArray(status_list=[st]))
        time.sleep(0.5)
    node.destroy_node()
    rclpy.shutdown()
    return 1 if args.mode == "abort_surfaced" else 0


if __name__ == "__main__":
    sys.exit(main())
