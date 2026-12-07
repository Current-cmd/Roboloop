"""Shared helpers: synthetic run directories with MCAP bags written by mcap-ros2-support."""
import json
import os
import subprocess
from pathlib import Path

import pytest
from mcap_ros2.writer import Writer

from roboloop.core.msgdefs import full_definition

START_NS = 1_700_000_000_000_000_000
HAVE_ROS = bool(os.environ.get("ROS_DISTRO")) and bool(os.environ.get("AMENT_PREFIX_PATH"))
needs_ros = pytest.mark.skipif(not HAVE_ROS, reason="source /opt/ros/jazzy/setup.bash first")


def make_run(run_dir: Path, messages, **meta_overrides) -> Path:
    """messages: iterable of (topic, ros_type, t_seconds, dict_msg)."""
    (run_dir / "bag").mkdir(parents=True, exist_ok=True)
    meta = {"adapter": "synthetic", "scenario": {"id": "s1", "split": "dev", "seed": 0, "params": {}},
            "start_ns": START_NS, "ready": True, "timed_out": False, "stalled": False,
            "timings": {"t_ready": 0.0, "t_end": 10.0}, "launch": {"stall_s": 2.0},
            "procs": [{"name": "app", "exit_code": 0, "exited_self": True}], "bag": "bag/bag_0.mcap",
            "run_dir": str(run_dir)}
    for key, value in meta_overrides.items():
        if isinstance(value, dict) and isinstance(meta.get(key), dict):
            meta[key] = {**meta[key], **value}
        else:
            meta[key] = value
    with open(run_dir / "bag" / "bag_0.mcap", "wb") as f:
        writer = Writer(f)
        schemas = {}
        for topic, rtype, t, msg in sorted(messages, key=lambda m: m[2]):
            if rtype not in schemas:
                schemas[rtype] = writer.register_msgdef(rtype, full_definition(rtype))
            ns = START_NS + int(t * 1e9)
            writer.write_message(topic, schemas[rtype], msg, log_time=ns, publish_time=ns)
        writer.finish()
    (run_dir / "episode.json").write_text(json.dumps(meta))
    return run_dir


def git_repo(path: Path, files: dict) -> Path:
    path.mkdir(parents=True, exist_ok=True)
    for rel, text in files.items():
        (path / rel).parent.mkdir(parents=True, exist_ok=True)
        (path / rel).write_text(text)
    subprocess.run(["git", "init", "-q"], cwd=path, check=True)
    commit(path, "init")
    return path


def commit(path: Path, msg: str) -> str:
    subprocess.run(["git", "add", "-A"], cwd=path, check=True)
    subprocess.run(["git", "-c", "user.email=t@t", "-c", "user.name=t", "commit", "-qm", msg], cwd=path, check=True)
    return subprocess.run(["git", "rev-parse", "HEAD"], cwd=path, capture_output=True, text=True).stdout.strip()


def status(uuid_byte: int, code: int) -> dict:
    return {"goal_info": {"goal_id": {"uuid": [uuid_byte] * 16}, "stamp": {"sec": 0, "nanosec": 0}}, "status": code}


def head(path: Path) -> str:
    return subprocess.run(["git", "-C", str(path), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
