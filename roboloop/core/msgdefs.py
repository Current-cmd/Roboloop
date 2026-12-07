"""Full ros2msg definitions from installed interface files.

rosbag2 sometimes stores an empty schema (e.g. action_msgs/msg/GoalStatusArray on Jazzy: "Message
definition ... not found"), which mcap_ros2 can't decode. BagEpisode falls back to this.
"""
from __future__ import annotations

import os
import re
from functools import lru_cache
from pathlib import Path

PRIMITIVES = {"bool", "byte", "char", "float32", "float64", "int8", "uint8", "int16", "uint16", "int32",
              "uint32", "int64", "uint64", "string", "wstring", "time", "duration"}
SEPARATOR = "=" * 80


def _split(type_name: str) -> tuple[str, str]:
    parts = type_name.split("/")
    return parts[0], parts[-1]


@lru_cache(maxsize=None)
def msg_text(type_name: str) -> str:
    pkg, name = _split(type_name)
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        path = Path(prefix) / "share" / pkg / "msg" / f"{name}.msg"
        if prefix and path.is_file():
            return path.read_text()
    raise FileNotFoundError(f"no installed definition for {type_name} (is the workspace sourced?)")


def _deps(pkg: str, text: str) -> list[str]:
    out = []
    for line in text.splitlines():
        tokens = line.split("#", 1)[0].split()
        if len(tokens) < 2:
            continue
        ftype = re.sub(r"\[.*?\]|<=\d+", "", tokens[0])  # constants are always primitive
        if ftype in PRIMITIVES:
            continue
        if ftype == "Header":
            ftype = "std_msgs/Header"
        elif "/" not in ftype:
            ftype = f"{pkg}/{ftype}"
        out.append(_split(ftype)[0] + "/" + _split(ftype)[1])
    return out


def full_definition(type_name: str) -> str:
    """Main definition followed by every dependency as "MSG: pkg/Name" sections (rosbag2 format)."""
    pkg, name = _split(type_name)
    seen: list[str] = []
    stack = _deps(pkg, msg_text(type_name))
    while stack:
        dep = stack.pop(0)
        if dep in seen:
            continue
        seen.append(dep)
        stack.extend(_deps(_split(dep)[0], msg_text(dep)))
    parts = [msg_text(type_name)] + [f"MSG: {dep}\n{msg_text(dep)}" for dep in seen]
    return f"\n{SEPARATOR}\n".join(parts)
