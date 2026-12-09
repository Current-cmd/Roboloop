"""Evaluator-owned geometry for the APEX-MR shadow world: pure-Python FK of the pinned URDF and the LEGO
lattice. Independent of lego_node: it does not link lego_manipulation or read the app's DH files.

- FK: urdf_parser_py (from /opt/ros/jazzy) parses fixtures/robot/dual_gp4.urdf (sha256 pinned in
  fixtures/manifest.json); the chain world -> <arm>_link_tool is composed from joint origins (xyz/rpy)
  and revolute axes with numpy.
- Lattice: a re-implementation of Lego::calc_brick_loc (stud pitch 8 mm, brick height 9.6 mm), using the
  frozen plate_calibration.json, world_base.txt and lego_library.json from fixtures/kit.
"""
from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path

import numpy as np

P_LEN = 0.008           # stud pitch (Lego.hpp P_len_)
BRICK_H = 0.0096        # brick height (Lego.hpp brick_height_m_)
KNOB_H = 0.0017         # stud height (Lego.hpp knob_height_)
LEN_OFFSET = 0.0        # Lego.hpp brick_len_offset_


# ---------------------------------------------------------------- transforms

def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_matrix(r, p, y):
    return rot_z(y) @ rot_y(p) @ rot_x(r)


def homog(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


def axis_angle(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def inv(T):
    R, t = T[:3, :3], T[:3, 3]
    return homog(R.T, -R.T @ t)


def rot_angle_deg(R):
    """Angle of a rotation matrix, degrees."""
    c = (np.trace(R) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def yaw_deg(R):
    return float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))


def quat_matrix(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose_matrix(pose):
    """geometry_msgs/Pose-like object -> 4x4."""
    o, p = pose.orientation, pose.position
    return homog(quat_matrix(o.x, o.y, o.z, o.w), [p.x, p.y, p.z])


# ---------------------------------------------------------------- FK

class Chain:
    """Serial chain from the URDF root to one link: list of (joint name or None, fixed T, axis)."""

    def __init__(self, urdf_text: str, tip: str):
        from urdf_parser_py.urdf import URDF
        robot = URDF.from_xml_string(urdf_text)
        by_child = {j.child: j for j in robot.joints}
        steps = []
        link = tip
        while link in by_child:
            j = by_child[link]
            o = j.origin
            xyz = o.xyz if o is not None and o.xyz is not None else [0, 0, 0]
            rpy = o.rpy if o is not None and o.rpy is not None else [0, 0, 0]
            T = homog(rpy_matrix(*rpy), xyz)
            moving = j.type in ("revolute", "continuous")
            if j.type == "prismatic":
                raise ValueError(f"prismatic joint {j.name} not supported")
            steps.append((j.name if moving else None, T, np.array(j.axis if j.axis else [0, 0, 1], float)))
            link = j.parent
        self.root = link
        self.tip = tip
        self.steps = list(reversed(steps))
        self.joints = [name for name, _, _ in self.steps if name]

    def fk(self, q: dict[str, float]) -> np.ndarray:
        T = np.eye(4)
        for name, Tj, axis in self.steps:
            T = T @ Tj
            if name:
                T = T @ homog(axis_angle(axis, q.get(name, 0.0)))
        return T


@lru_cache(maxsize=4)
def chains(urdf_path: str) -> dict[str, Chain]:
    text = Path(urdf_path).read_text()
    return {arm: Chain(text, f"{arm}_link_tool") for arm in ("left_arm", "right_arm")}


# ---------------------------------------------------------------- LEGO lattice

def load_mat(path: Path) -> np.ndarray:
    rows = [[float(v) for v in line.split()] for line in Path(path).read_text().splitlines() if line.strip()]
    return np.array(rows)


class Lattice:
    def __init__(self, kit: Path):
        kit = Path(kit)
        self.world_base = load_mat(kit / "robot_properties" / "world_base.txt")
        self.library = json.loads((kit / "lego_library.json").read_text())
        calib = json.loads((kit / "plate_calibration.json").read_text())
        self.plates = {}
        for name in ("storage_plate", "assemble_plate"):
            c = calib[name]
            T = homog(rpy_matrix(c["roll"], c["pitch"], c["yaw"]), [c["x"], c["y"], c["z"]])
            self.plates[name] = (self.world_base @ T, int(c["width"]), int(c["height"]))

    def brick_dims(self, brick: str) -> tuple[int, int]:
        bid = brick[1:brick.index("_")]
        lib = self.library[bid]
        return int(lib["height"]), int(lib["width"])

    def brick_pose(self, brick: str, plate: str, ori: int, x: int, y: int, z: int) -> np.ndarray:
        """Lego::calc_brick_loc."""
        bh, bw = self.brick_dims(brick)
        ref, pw, ph = self.plates[plate]
        brick_off = homog(t=[x * P_LEN - LEN_OFFSET, y * P_LEN - LEN_OFFSET, z * BRICK_H])
        center = homog(t=[(bh * P_LEN - LEN_OFFSET) / 2.0, (bw * P_LEN - LEN_OFFSET) / 2.0, 0.0])
        topleft = homog(t=[-(pw * P_LEN - LEN_OFFSET) / 2.0, -(ph * P_LEN - LEN_OFFSET) / 2.0, 0.0])
        if ori == 1:
            center[1, 3] = -center[1, 3]
            return ref @ topleft @ brick_off @ homog(rot_z(np.pi / 2)) @ center
        return ref @ topleft @ brick_off @ center


def brick_name(brick_id, brick_seq) -> str:
    return f"b{int(brick_id)}_{str(brick_seq).split('.')[0]}"


def task_truth(kit: Path, seq_json: Path, task: str) -> tuple[dict, dict]:
    """(initial pose per brick from env_setup, target pose per brick from the assigned sequence)."""
    lat = Lattice(kit)
    env = json.loads((Path(kit) / "env_setup" / f"env_setup_{task}.json").read_text())
    initial = {name: lat.brick_pose(name, "storage_plate", int(v["ori"]), int(v["x"]), int(v["y"]), int(v["z"]))
               for name, v in env.items() if name.startswith("b")}
    seq = json.loads(Path(seq_json).read_text())
    targets = {}
    for key in sorted(seq, key=int):
        step = seq[key]
        name = brick_name(step["brick_id"], step["brick_seq"])
        targets[name] = {"step": int(key), "pose": lat.brick_pose(name, "assemble_plate", int(step["ori"]),
                                                                  int(step["x"]), int(step["y"]), int(step["z"])),
                         "robot": int(step.get("robot_id", 0)),
                         "manipulate_type": int(step.get("manipulate_type", 0))}
    return initial, targets
