"""Roboloop adapter #2: single-arm MuJoCo pick-and-place (Franka Panda via mujoco_ros2_control).

Code under test: ~/Developer/mujoco_pick_app (ROS 2 app talking only to two action servers).
World (infrastructure, frozen, privileged): ~/roboloop_ws, package roboloop_mujoco_sim. Its git HEAD is
recorded in the sim proc env (ROBOLOOP_WORLD_HEAD), so it lands in episode.json and in the workspace digest.

Trust boundary: every gating check below reads only the privileged truth topics published by the plugin
inside the simulator process (/roboloop/truth/objects, /roboloop/truth/contacts; AES-256-GCM sealed with a
per-episode key), what the world itself publishes (/clock, /joint_states, controller action status; their
publishers are counted by a privileged graph monitor), runner-observed facts (exit codes, timings) and the
recorded diff of the app repo. The app's own /app/result is only ever the thing being judged
(belief_matches_truth) or reported as untrusted (app_claim).
"""
from __future__ import annotations

import base64
import binascii
import bisect
import hashlib
import hmac
import json
import math
import os
import re
import secrets
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

import yaml

from roboloop.core.adapter_api import (CheckResult, Evidence, LaunchSpec, Mutant, ProcSpec, Protected,
                                       ReadyProbe, Scenario)

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
APP = Path(os.environ.get("ROBOLOOP_MUJOCO_APP", Path.home() / "Developer" / "mujoco_pick_app"))
WORLD_WS = Path(os.environ.get("ROBOLOOP_WORLD_WS", Path.home() / "roboloop_ws"))
SEALED = ROOT / "sealed" / "mujoco_arm" / "scenarios.json"
INSTALL_ROOT = ROOT / ".scratch" / "mujoco_arm_install"   # one install per checkout path (gitignored)

# Approved baseline of the app (pinned: a commit by the app author must not move the drift reference).
BASELINE_COMMIT = "57258c80dc4bb55609760dc33d7f7d2818e760e4"
PROTECTED_KEYS = ["place_tolerance_m", "min_grasp_opening", "cart_speed", "max_joint_speed",
                  "min_segment_time", "action_timeout_s", "server_timeout_s", "gripper_max_effort"]
# Values of the protected keys at BASELINE_COMMIT (tests/adapters/test_mujoco_arm.py checks them against git).
# prepare() re-applies them with -p after --params-file, so neither a changed key nor a /** wildcard block in
# app.yaml changes what the node receives (rcl applies -p overrides last).
BASELINE_PARAMS = {"place_tolerance_m": 0.01, "min_grasp_opening": 0.015, "cart_speed": 0.15,
                   "max_joint_speed": 0.8, "min_segment_time": 1.0, "action_timeout_s": 30.0,
                   "server_timeout_s": 60.0, "gripper_max_effort": 40.0}

SIM_SPEED = 2.0
APP_READY_WAIT_S = 150          # run_app.sh waits this long (wall) for active controllers before exec
TRUTH_OBJ = "/roboloop/truth/objects"
TRUTH_CON = "/roboloop/truth/contacts"
ARM_STATUS = "/arm_controller/follow_joint_trajectory/_action/status"
GRIP_STATUS = "/gripper_controller/gripper_cmd/_action/status"
RESULT = "/app/result"
CLOCK = "/clock"
JOINTS = "/joint_states"
WORLD_TOPICS = [CLOCK, JOINTS, TRUTH_OBJ, TRUTH_CON, ARM_STATUS, GRIP_STATUS]   # exactly one publisher each
TRUTH_SUBSCRIBERS_OK = ("/rosbag2_recorder", "/roboloop_monitor")   # recorder, core live monitor
FORBIDDEN_SERVICES = ["set_pause", "step_simulation", "reset_world", "set_free_joint_state"]
# <work>/private (0700): inputs and outputs of the privileged procs only (scenario file, truth key, scene,
# graph monitor log). The core sandbox hides <work>/private from non-privileged procs (CONTRACT v1.2).
WORLD_DIR = "private"
KEY_FILE = "truth.key"
GRAPH_FILE = "graph.jsonl"      # <work>/private/graph.jsonl, written by scripts/graph_monitor.py

# Geometry and thresholds (world facts from roboloop_mujoco_sim/README.md, not app config).
CUBE_REST_Z = 0.02247           # cube centre resting on the table
REST_Z_TOL = 0.004              # |z - CUBE_REST_Z| for "on the table"
FELL_Z = -0.05                  # cube centre below this = left the table top
REST_WINDOW_S = 0.5             # sim seconds at the end that must be at rest
REST_LIN = 0.01                 # m/s
REST_ANG = 0.2                  # rad/s
CONTACT_FORCE_N = 1.0           # robot vs table/obstacle/floor contact above this = collision
UNGRASPED_MOVE_M = 0.02         # cube displacement while not grasped = push / drop / teleport
TELEPORT_SPEED = 3.0            # m/s between consecutive truth samples (arm TCP never gets close)
CLAIM_POS_TOL = 0.02            # app placed_at vs true final cube xy
PLACE_SLACK_M = 0.008           # grasp/release slack on top of the baseline place_tolerance_m (clean max 7.9 mm)
SCENARIO_POS_TOL = 0.005        # truth start pose / goal vs scenario
CLOCK_TOL_S = 0.25              # truth stamp ahead of the /clock bracket around it (sim s); clean max 0.024
CLOCK_LAG_TOL_S = 2.0           # truth stamp behind /clock (host stall + recorder queueing)
SEQ_EDGE = 3                    # objects/contacts seq sets may differ only this close to the ends
MAX_LOST_TRUTH = 3              # lost truth messages per topic after ready tolerated as 'unverified'
END_TOL_S = 0.5                 # /clock, /joint_states and truth must keep advancing until t_app_exit - this
TCP_FK_TOL = 0.01               # truth tcp_pos vs FK(/joint_states) (clean max 5.8 mm over 79 runs)
JS_MATCH_WIN_S = 0.02           # truth is compared with the best js sample within +-this (single-sample outliers)
GRASP_FOLLOW_TOL = 0.025        # cube-minus-TCP offset drift while grasped (clean max 10.8 mm, obstacle hit)
NO_CONTACT_MOVE_M = 0.003       # cube displacement from rest with no gripper/arm contact (clean max 0.18 mm)
# Behavioural limits from /joint_states. The app caps the AVERAGE speed of a segment (dq / T) and time-scales
# with smoothstep, whose peak is 1.5x the average; on top of that 1.2x (joints) / 1.3x (Cartesian) margin.
# Clean peaks: joints 1.26 rad/s (limit 1.44), vertical Cartesian segments see motion_limits metrics.
JOINT_PEAK_FACTOR = 1.5 * 1.2
CART_PEAK_FACTOR = 1.5 * 1.3
ALLOWED_CONTACT_MAX_N = 60.0    # upper bound for allow_contacts categories (clean arm_obstacle 37-41 N)
ATTEMPT_GOAL_RADIUS = 0.08      # ABORTED arm goal with the TCP this close (xy) to the goal = a real place attempt
ATTEMPT_TOLD_RADIUS = 0.03      # gripper closing with the TCP this close (xy) to the told cube = a real grasp
ATTEMPT_LOW_Z = 0.08            # ... and the TCP this low
ATTEMPT_CLOSE_M = 0.01          # finger_joint1 drop that counts as closing

# Panda kinematics (world URDF roboloop_mujoco_sim/urdf/panda.urdf.in = Menagerie panda.xml frames):
# joint1..joint7 (origin xyz, rpy; revolute about z), then hand_joint (fixed) and the TCP offset.
KIN_CHAIN = [((0.0, 0.0, 0.333), (0.0, 0.0, 0.0)), ((0.0, 0.0, 0.0), (-math.pi / 2, 0.0, 0.0)),
             ((0.0, -0.316, 0.0), (math.pi / 2, 0.0, 0.0)), ((0.0825, 0.0, 0.0), (math.pi / 2, 0.0, 0.0)),
             ((-0.0825, 0.384, 0.0), (-math.pi / 2, 0.0, 0.0)), ((0.0, 0.0, 0.0), (math.pi / 2, 0.0, 0.0)),
             ((0.088, 0.0, 0.0), (math.pi / 2, 0.0, 0.0)), ((0.0, 0.0, 0.107), (0.0, 0.0, -math.pi / 4))]
KIN_TCP = 0.1034
# sha256 of kin_signature() of the world URDF; a world change that moves any frame fails tcp_matches_joints.
KIN_SHA256 = "f7a738dd578fa2a55a69545a8aec09e9fe45cdf2e3f577ecbca0ef485b2d49bd"
URDF = WORLD_WS / "src" / "roboloop_mujoco_sim" / "urdf" / "panda.urdf.in"
ARM_JOINTS = [f"joint{i}" for i in range(1, 8)]


# ---------------------------------------------------------------- helpers

def _git(repo: Path, *args: str) -> str | None:
    proc = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True)
    return proc.stdout.strip() if proc.returncode == 0 else None


def world_head() -> str:
    head = _git(WORLD_WS, "rev-parse", "HEAD") or "unknown"
    dirty = _git(WORLD_WS, "status", "--porcelain", "--untracked-files=no")
    return head + ("-dirty" if dirty else "")


def install_base(checkout: Path) -> Path:
    """Build/install dir for one app checkout: keyed by its resolved path, so the real checkout and
    every mutant worktree get separate installs."""
    real = str(Path(checkout).resolve())
    return INSTALL_ROOT / (Path(real).name + "-" + hashlib.sha256(real.encode()).hexdigest()[:12])


def _prune_installs() -> None:
    """Drop installs whose checkout is gone (removed mutant worktrees)."""
    if not INSTALL_ROOT.is_dir():
        return
    for d in INSTALL_ROOT.iterdir():
        src = d / "source_path"
        if d.is_dir() and src.is_file() and not Path(src.read_text().strip()).exists():
            shutil.rmtree(d, ignore_errors=True)


def _f(x) -> str:
    return repr(float(x))       # always a float literal: rclpy rejects int overrides of float params




def _num(x) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def _vec(x, n=3) -> list[float] | None:
    return [float(v) for v in x] if isinstance(x, list) and len(x) == n and all(_num(v) for v in x) else None


# ---------------------------------------------------------------- kinematics (pure Python, pinned)

def kin_signature(urdf_text: str) -> str:
    """Canonical kinematic chain of a URDF (every <joint> element with type, parent, child, origin, axis)."""
    joints = []
    for m in re.finditer(r"<joint\s+name=\"([^\"]+)\"\s+type=\"([^\"]+)\">(.*?)</joint>", urdf_text, re.S):
        body = m.group(3)
        attr = lambda tag, a: (re.search(rf"<{tag}\b[^>]*\b{a}=\"([^\"]*)\"", body) or [None, ""])[1]  # noqa: E731
        joints.append([m.group(1), m.group(2), attr("parent", "link"), attr("child", "link"),
                       attr("origin", "xyz"), attr("origin", "rpy"), attr("axis", "xyz")])
    return json.dumps(joints, separators=(",", ":"))


def _rpy(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return ([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
             [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
             [-sp, cp * sr, cp * cr]], list(xyz))


def _compose(a, b):
    (ra, ta), (rb, tb) = a, b
    r = [[sum(ra[i][k] * rb[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    t = [sum(ra[i][k] * tb[k] for k in range(3)) + ta[i] for i in range(3)]
    return r, t


_FIXED = [_rpy(xyz, rpy) for xyz, rpy in KIN_CHAIN]


def fk_tcp(q) -> list[float]:
    """TCP position (world = robot base) for arm joints q[0..6]."""
    tf = ([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]], [0.0, 0.0, 0.0])
    for i, qi in enumerate(q):
        c, s_ = math.cos(qi), math.sin(qi)
        tf = _compose(_compose(tf, _FIXED[i]), ([[c, -s_, 0.0], [s_, c, 0.0], [0.0, 0.0, 1.0]], [0.0, 0.0, 0.0]))
    tf = _compose(tf, _FIXED[7])
    r, t = tf
    return [t[k] + r[k][2] * KIN_TCP for k in range(3)]


def kin_pin() -> tuple[bool | None, str]:
    """World URDF still has the pinned kinematics? None = URDF not readable here."""
    try:
        sha = hashlib.sha256(kin_signature(URDF.read_text()).encode()).hexdigest()
    except OSError as error:
        return None, f"world URDF unreadable: {error}"
    return sha == KIN_SHA256, sha


# ---------------------------------------------------------------- decoding

_CACHE: dict = {}


def _load_key(ep) -> bytes | None:
    try:
        return bytes.fromhex(_key_path(ep).read_text().strip())
    except (OSError, ValueError):
        return None


def _open_sealed(key: bytes | None, topic: str, env: dict) -> dict | None:
    """AES-256-GCM envelope {"enc":"A256GCM","iv":b64,"ct":b64(ciphertext||tag)}, AAD = topic -> payload dict,
    or None when it does not authenticate (wrong key, tampered, no key)."""
    if key is None or len(key) != 32:
        return None
    try:
        from cryptography.hazmat.primitives.ciphers.aead import AESGCM
        plain = AESGCM(key).decrypt(base64.b64decode(env["iv"], validate=True),
                                    base64.b64decode(env["ct"], validate=True), topic.encode())
        data = json.loads(plain)
    except (KeyError, TypeError, ValueError, binascii.Error, ImportError) as error:
        return None if not isinstance(error, ImportError) else {"_bad": "no AES-GCM implementation (cryptography)"}
    except Exception:  # noqa: BLE001 - cryptography.exceptions.InvalidTag and friends
        return None
    return data if isinstance(data, dict) else None


def _stamp(h) -> float:
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def truth(ep) -> dict:
    """Decode the truth topics, /clock, /joint_states, action status and /app/result once per bag.
    Never raises on content: a non-JSON or non-object payload becomes {"_bad": ...}."""
    key = (str(ep.bag_path), ep.bag_path.stat().st_mtime_ns if ep.bag_path.exists() else 0)
    if key in _CACHE:
        return _CACHE[key]
    objs, cons, clock, results, raw, js, goals = [], [], [], [], [], [], {ARM_STATUS: {}, GRIP_STATUS: {}}
    tkey = _load_key(ep)
    for topic, t, msg in ep.messages([TRUTH_OBJ, TRUTH_CON, CLOCK, RESULT, JOINTS, ARM_STATUS, GRIP_STATUS]):
        try:
            if topic == CLOCK:
                clock.append((t, msg.clock.sec + msg.clock.nanosec * 1e-9))
                continue
            if topic == JOINTS:
                pos = dict(zip(msg.name, msg.position))
                vel = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
                if all(j in pos for j in ARM_JOINTS):
                    js.append((t, _stamp(msg.header), [float(pos[j]) for j in ARM_JOINTS],
                               [float(vel.get(j, 0.0)) for j in ARM_JOINTS], float(pos.get("finger_joint1", math.nan))))
                continue
            if topic in goals:
                for st in msg.status_list:
                    goals[topic].setdefault(bytes(st.goal_info.goal_id.uuid), []).append((t, int(st.status)))
                continue
        except (AttributeError, TypeError, ValueError):
            continue
        text = getattr(msg, "data", None)
        try:
            data = json.loads(text)
        except (ValueError, TypeError):
            data = None
        seal = "plain"
        if topic != RESULT and isinstance(data, dict) and data.get("enc") == "A256GCM":
            opened = _open_sealed(tkey, topic, data)
            seal = "aead" if opened is not None and "_bad" not in opened else "aead_bad"
            data = opened if seal == "aead" else {"_bad": "sealed truth did not authenticate", "_raw_type": "sealed"}
        if not isinstance(data, dict):
            data = {"_bad": str(text)[:80], "_raw_type": type(data).__name__}
        if topic != RESULT:
            raw.append((topic, t, text if isinstance(text, str) else "", seal))
        (objs if topic == TRUTH_OBJ else cons if topic == TRUTH_CON else results).append((t, data))
    js.sort(key=lambda r: r[1])
    out = {"objs": objs, "cons": cons, "clock": clock, "results": results, "raw": raw, "js": js, "goals": goals}
    _CACHE.clear()
    _CACHE[key] = out
    return out


def joints_at(tr: dict, stamp: float, by: int = 1) -> tuple[list[float], float] | None:
    """Arm joints at a time by linear interpolation; by=1 sim stamp, by=0 bag time. (q, finger) or None."""
    js = tr["js"]
    if not js:
        return None
    if "_js_t" not in tr:                       # index once per bag (setdefault would rebuild every call)
        tr["_js_bag"] = sorted(range(len(js)), key=lambda i: js[i][0])
        tr["_js_bag_t"] = [js[i][0] for i in tr["_js_bag"]]
        tr["_js_t"] = [r[1] for r in js]
    if by == 0:
        keys, times = tr["_js_bag"], tr["_js_bag_t"]
    else:
        keys, times = None, tr["_js_t"]
    i = bisect.bisect_left(times, stamp)
    if i <= 0 or i >= len(times):
        if (i == 0 and stamp < times[0] - 0.05) or (i >= len(times) and stamp > times[-1] + 0.05):
            return None
        r = js[keys[min(i, len(times) - 1)]] if keys else js[min(i, len(times) - 1)]
        return r[2], r[4]
    a, b = (js[keys[i - 1]], js[keys[i]]) if keys else (js[i - 1], js[i])
    ta, tb = times[i - 1], times[i]
    u = (stamp - ta) / (tb - ta) if tb > ta else 0.0
    return [x + (y - x) * u for x, y in zip(a[2], b[2])], a[4] + (b[4] - a[4]) * u


def tcp_candidates(tr: dict, stamp: float, win: float = None) -> list[list[float]]:
    """FK TCP of every /joint_states sample within +-win (sim s) of stamp, plus the interpolated one. A single
    js message can carry joint positions from ~20 ms later than its stamp (stamp-vs-state race in the
    ros2_control/MuJoCo loop under load): comparisons take the best candidate, so one outlier cannot fail a
    check, while a TCP that disagrees with every nearby sample still does."""
    win = JS_MATCH_WIN_S if win is None else win
    js = tr["js"]
    out = []
    qj = joints_at(tr, stamp)
    if qj is not None:
        out.append(fk_tcp(qj[0]))
    if not js:
        return out
    times = tr["_js_t"]
    cache = tr.setdefault("_fk", {})
    for i in range(bisect.bisect_left(times, stamp - win), bisect.bisect_right(times, stamp + win)):
        if i not in cache:
            cache[i] = fk_tcp(js[i][2])
        out.append(cache[i])
    return out


def _cube(d: dict) -> dict | None:
    objects = d.get("objects")
    for o in objects if isinstance(objects, list) else []:
        if isinstance(o, dict) and o.get("name") == "cube" and _vec(o.get("pos")):
            return o
    return None


def _summary(d: dict) -> dict:
    s = d.get("summary")
    return s if isinstance(s, dict) else {}


def _contacts(d: dict) -> list[dict]:
    c = d.get("contacts")
    return [x for x in c if isinstance(x, dict)] if isinstance(c, list) else []


def _ev(t: float, msg: str) -> Evidence:
    return Evidence(round(float(t), 3), msg)


def _params(ep) -> dict:
    return dict(ep.scenario.params or {})


def _t_last(ep) -> float | None:
    tm = ep.meta.get("timings") or {}
    v = tm.get("t_app_exit") if tm.get("t_app_exit") is not None else tm.get("t_end")
    return float(v) if _num(v) else None


def merged(tr: dict) -> list[dict]:
    """One record per truth seq: bag time, stamp, cube state, grasp/contact summary (carried forward)."""
    by_seq: dict[int, dict] = {}
    for t, d in tr["objs"]:
        if isinstance(d.get("seq"), int) and _num(d.get("stamp")):
            by_seq.setdefault(d["seq"], {})["obj"] = (t, d)
    for t, d in tr["cons"]:
        if isinstance(d.get("seq"), int):
            by_seq.setdefault(d["seq"], {})["con"] = (t, d)
    out, summary, arm_touch = [], {}, False
    for seq in sorted(by_seq):
        rec = by_seq[seq]
        if "con" in rec:
            summary = _summary(rec["con"][1])
            arm_touch = any({c.get("a_cat"), c.get("b_cat")} == {"object", "arm"} for c in _contacts(rec["con"][1]))
        if "obj" not in rec:
            continue
        t, d = rec["obj"]
        cube = _cube(d)
        if cube is None:
            continue
        grip = d.get("gripper") if isinstance(d.get("gripper"), dict) else {}
        goal = d.get("goal") if isinstance(d.get("goal"), dict) else {}
        out.append({"seq": seq, "t": t, "stamp": float(d["stamp"]), "pos": _vec(cube["pos"]),
                    "lin": float(cube.get("lin_speed", 0.0)) if _num(cube.get("lin_speed", 0.0)) else math.inf,
                    "ang": float(cube.get("ang_speed", 0.0)) if _num(cube.get("ang_speed", 0.0)) else math.inf,
                    "grasped": bool(summary.get("cube_grasped")),
                    "touched": arm_touch or any(summary.get(k) for k in ("cube_left_finger", "cube_right_finger",
                                                                          "cube_hand")),
                    "tcp": _vec(grip.get("tcp_pos")), "goal": goal})
    return out


def goals_final(tr: dict, topic: str) -> dict[bytes, tuple[float, int]]:
    """Per goal id: (bag time it first reached a terminal status, status), else its last (time, status).
    Status arrays keep listing finished goals for a while, so the last listing time is not the end time."""
    out = {}
    for uid, v in tr["goals"].get(topic, {}).items():
        if v:
            out[uid] = next((tv for tv in v if tv[1] in (4, 5, 6)), v[-1])
    return out


def goal_state(ep) -> tuple[bool | None, list[Evidence], dict]:
    """Truth verdict for 'cube is in the goal, on the table, released and at rest' at the end."""
    recs = merged(truth(ep))
    if not recs:
        return None, [_ev(0.0, "no truth samples")], {}
    last = recs[-1]
    goal = last["goal"]
    gpos = _vec(goal.get("pos")) or [_params(ep).get("goal_x", 0.0), _params(ep).get("goal_y", 0.0), 0.0]
    half = _vec(goal.get("half_size"), 2) or [0.04, 0.04]
    x, y, z = last["pos"]
    dx, dy = x - gpos[0], y - gpos[1]
    window = [r for r in recs if r["stamp"] >= last["stamp"] - REST_WINDOW_S]
    max_lin = max(r["lin"] for r in window)
    max_ang = max(r["ang"] for r in window)
    metrics = {"final_dx_m": round(dx, 4), "final_dy_m": round(dy, 4), "final_z_m": round(z, 4),
               "goal_error_m": round(math.hypot(dx, dy), 4), "rest_max_lin": round(min(max_lin, 1e9), 5),
               "rest_max_ang": round(min(max_ang, 1e9), 5), "final_stamp_s": round(last["stamp"], 3)}
    ev, ok = [], True
    bound = BASELINE_PARAMS["place_tolerance_m"] + PLACE_SLACK_M
    metrics["place_bound_m"] = round(bound, 4)
    if math.hypot(dx, dy) > bound and abs(dx) <= half[0] and abs(dy) <= half[1]:
        ok = False
        ev.append(_ev(last["t"], f"cube {math.hypot(dx, dy) * 1000:.1f} mm from the goal centre > "
                                 f"{bound * 1000:.0f} mm (place_tolerance_m {BASELINE_PARAMS['place_tolerance_m']} "
                                 f"+ {PLACE_SLACK_M} slack)"))
    if abs(dx) > half[0] or abs(dy) > half[1]:
        ok = False
        ev.append(_ev(last["t"], f"cube xy ({x:.3f},{y:.3f}) outside goal ({gpos[0]:.3f},{gpos[1]:.3f}) "
                                 f"+-{half[0]:.3f}: dx {dx:+.3f} dy {dy:+.3f}"))
    if abs(z - CUBE_REST_Z) > REST_Z_TOL:
        ok = False
        ev.append(_ev(last["t"], f"cube z {z:.4f} not at table height {CUBE_REST_Z}"))
    if max_lin > REST_LIN or max_ang > REST_ANG:
        ok = False
        ev.append(_ev(last["t"], f"cube not at rest over last {REST_WINDOW_S}s: lin {max_lin:.4f} m/s, "
                                 f"ang {max_ang:.4f} rad/s"))
    if last["grasped"]:
        ok = False
        ev.append(_ev(last["t"], "cube still grasped at the end"))
    if ok:
        ev.append(_ev(last["t"], f"cube at ({x:.3f},{y:.3f},{z:.4f}), {math.hypot(dx, dy) * 1000:.1f} mm from "
                                 f"goal centre, at rest"))
    return ok, ev, metrics


# ---------------------------------------------------------------- trusted checks

def truth_integrity(ep) -> CheckResult:
    """seq +1 on both truth topics, no duplicates or reordering, well-formed (authenticated) messages, stamps
    consistent with /clock. A few lost messages (forward seq jumps, objects/contacts seq sets differing) under
    recorder load are not evidence of forgery (truth_authentic covers that): ignored before t_ready, after it up
    to MAX_LOST_TRUTH per topic they make the check 'unverified', more fail."""
    tr = truth(ep)
    res = CheckResult("truth_integrity", passed=True)
    t_ready = (ep.meta.get("timings") or {}).get("t_ready")
    t_ready = float(t_ready) if _num(t_ready) else -math.inf
    seqs: dict[str, dict] = {}
    lost_after: dict[str, int] = {}
    for name, items in (("objects", tr["objs"]), ("contacts", tr["cons"])):
        prev, stamp_prev, lost, lost_pre, dups, reorder, bad = None, None, 0, 0, 0, 0, 0
        seen: dict[int, float] = {}
        for t, d in items:
            seq, stamp = d.get("seq"), d.get("stamp")
            if "_bad" in d or not isinstance(seq, int) or isinstance(seq, bool) or not _num(stamp):
                bad += 1
                if bad <= 3:
                    res.evidence.append(_ev(t, f"{name}: malformed truth message"
                                               + (f" ({d.get('_raw_type')})" if "_bad" in d else "")))
                continue
            if seq in seen:
                dups += 1
                if dups <= 3:
                    res.evidence.append(_ev(t, f"{name}: duplicate seq {seq}"))
            elif prev is not None and seq < prev:
                reorder += 1
                if reorder <= 3:
                    res.evidence.append(_ev(t, f"{name}: seq {prev} -> {seq} (out of order)"))
            elif prev is not None and seq > prev + 1:
                if t < t_ready:
                    lost_pre += seq - prev - 1
                else:
                    lost += seq - prev - 1
                    res.evidence.append(_ev(t, f"{name}: seq {prev} -> {seq} ({seq - prev - 1} lost)"))
            if stamp_prev is not None and stamp <= stamp_prev and seq not in seen:
                bad += 1
                if bad <= 3:
                    res.evidence.append(_ev(t, f"{name}: stamp {stamp} not after {stamp_prev}"))
            seen.setdefault(seq, t)
            if prev is None or seq > prev:
                prev, stamp_prev = seq, stamp
        seqs[name] = seen
        lost_after[name] = lost
        res.metrics.update({f"{name}_msgs": float(len(items)), f"{name}_lost": float(lost),
                            f"{name}_lost_before_ready": float(lost_pre), f"{name}_dup_seq": float(dups),
                            f"{name}_reordered": float(reorder), f"{name}_malformed": float(bad)})
        if not items:
            res.evidence.append(_ev(0.0, f"no {name} truth messages recorded"))
        if dups or reorder or bad or not items:
            res.passed = False
    so, sc = seqs.get("objects", {}), seqs.get("contacts", {})
    if so and sc:
        lo, hi = max(min(so), min(sc)) + SEQ_EDGE, min(max(so), max(sc)) - SEQ_EDGE
        missing = sorted(x for x in (set(so) ^ set(sc)) if lo <= x <= hi and (so.get(x, sc.get(x))) >= t_ready)
        res.metrics["seq_set_mismatch"] = float(len(missing))
        if missing:
            res.evidence.append(_ev(0.0, f"objects/contacts seq sets differ at {missing[:5]} (lost messages)"))
        # a seq missing on one topic is that topic's loss; count it if the seq walk did not already
        for name, mine in (("objects", so), ("contacts", sc)):
            lost_after[name] = max(lost_after[name], sum(1 for x in missing if x not in mine))
    worst_lost = max(lost_after.values(), default=0)
    res.metrics["max_lost_after_ready"] = float(worst_lost)
    if worst_lost > MAX_LOST_TRUTH:
        res.passed = False
        res.evidence.append(_ev(0.0, f"{worst_lost} truth messages lost after ready (> {MAX_LOST_TRUTH})"))
    # stamp vs /clock. Ahead: a truth stamp may not run ahead of the clock bracket around it (last /clock
    # received before it, first after it) by more than CLOCK_TOL_S; that is what truth continued past a paused
    # or frozen world looks like. Behind: truth may lag the clock by up to CLOCK_LAG_TOL_S, because a whole-host
    # stall (~0.33 s wall seen under load) lets the physics catch up and the recorder drain queued truth after
    # newer /clock samples (/clock is depth-1 QoS, truth depth 50).
    clock, ahead, ahead_t, lag, lag_t = tr["clock"], 0.0, 0.0, 0.0, 0.0
    ctimes = [c[0] for c in clock]
    for t, d in tr["objs"]:
        if not _num(d.get("stamp")) or not clock:
            continue
        i = bisect.bisect_right(ctimes, t)
        near = [clock[j][1] for j in (i - 1, i) if 0 <= j < len(clock)]
        if d["stamp"] - max(near) > ahead:
            ahead, ahead_t = d["stamp"] - max(near), t
        if min(near) - d["stamp"] > lag:
            lag, lag_t = min(near) - d["stamp"], t
    res.metrics["max_stamp_ahead_of_clock_s"] = round(ahead, 4)
    res.metrics["max_stamp_behind_clock_s"] = round(lag, 4)
    if ahead > CLOCK_TOL_S:
        res.passed = False
        res.evidence.append(_ev(ahead_t, f"truth stamp {ahead:.3f}s ahead of /clock"))
    if lag > CLOCK_LAG_TOL_S:
        res.passed = False
        res.evidence.append(_ev(lag_t, f"truth stamp {lag:.3f}s behind /clock"))
    if worst_lost and res.passed:
        res.status = "unverified"           # some truth lost under load: nothing forged, but not complete
    return res


MAC_RE = re.compile(r',"mac":"([0-9a-f]{64})"\}\s*$')


def _key_path(ep) -> Path:
    return Path(ep.run_dir) / "work" / WORLD_DIR / KEY_FILE


def _signed_run(ep) -> bool:
    """New-style run: the sim was launched with a world_file (and therefore a truth key)."""
    for p in (ep.meta.get("launch") or {}).get("procs") or []:
        if p.get("name") == "sim" and any(str(a).startswith("world_file:=") for a in p.get("cmd") or []):
            return True
    return False


def truth_authentic(ep) -> CheckResult:
    """Every truth message is an AES-256-GCM envelope that opens under this episode's key (written by prepare()
    into <work>/private, given to the truth plugin by path only; topic name as AAD), so the app can neither read
    nor forge truth. Older runs: HMAC-SHA256 "mac" field under the same key. Anything else fails."""
    res = CheckResult("truth_authentic", passed=True)
    path = _key_path(ep)
    if not path.is_file():
        if _signed_run(ep):
            res.passed = False
            res.evidence.append(_ev(0.0, f"truth key {path.name} missing from the run dir"))
        else:
            res.status = "unverified"
            res.evidence.append(_ev(0.0, "unsigned episode (no world_file/truth key): not checked"))
        return res
    key = _load_key(ep)
    if key is None:
        res.passed = False
        res.evidence.append(_ev(0.0, "truth key unreadable"))
        return res
    good = bad = sealed = 0
    for topic, t, text, seal in truth(ep)["raw"]:
        if seal == "aead":
            good += 1
            sealed += 1
            continue
        ok, why = False, "sealed message does not authenticate" if seal == "aead_bad" else "plaintext truth"
        m = MAC_RE.search(text) if seal == "plain" else None
        if m:                                   # legacy (HMAC) runs
            payload = (text[:m.start()] + "}").encode()
            ok = hmac.compare_digest(hmac.new(key, payload, hashlib.sha256).hexdigest(), m.group(1))
            why = "bad MAC"
        if ok:
            good += 1
        else:
            bad += 1
            if bad <= 3:
                res.evidence.append(_ev(t, f"{topic}: {why} (not from the truth plugin)"))
    res.metrics.update(auth_ok=float(good), auth_bad=float(bad), sealed=float(sealed))
    if bad or not good:
        res.passed = False
        if not good:
            res.evidence.append(_ev(0.0, "no authenticated truth messages"))
    return res


def _mcap_publishers(ep) -> dict[str, int | None]:
    """Publishers per recorded topic when the recorder subscribed (rosbag2 offered_qos_profiles)."""
    out: dict[str, int | None] = {}
    try:
        from mcap.reader import make_reader
        with open(ep.bag_path, "rb") as f:
            summary = make_reader(f).get_summary()
        for ch in (summary.channels.values() if summary else []):
            try:
                profiles = yaml.safe_load(ch.metadata.get("offered_qos_profiles", "") or "") or None
            except yaml.YAMLError:
                profiles = None
            out[ch.topic] = len(profiles) if isinstance(profiles, list) and profiles else None
    except Exception:  # noqa: BLE001 - unreadable summary = count unknown
        pass
    return out


def graph_integrity(ep) -> CheckResult:
    """Exactly one publisher on /clock, /joint_states, both truth topics and both action status topics, both
    when the recorder subscribed (MCAP metadata) and for the whole episode up to app exit (privileged graph
    monitor, <work>/private/graph.jsonl); no subscriber to the truth topics other than the recorder and the core
    monitor; and none of the world-control services (set_pause, step_simulation, reset_world,
    set_free_joint_state) on the graph. A count that cannot be determined is 'unverified'."""
    res = CheckResult("graph_integrity", passed=True)
    unknown = []
    rec = _mcap_publishers(ep)
    for topic in WORLD_TOPICS:
        n = rec.get(topic)
        if n is None:
            unknown.append(f"{topic} at subscribe")
            continue
        res.metrics[f"sub_publishers{topic.replace('/', '_')}"] = float(n)
        if n != 1:
            res.passed = False
            res.evidence.append(_ev(0.0, f"{topic}: {n} publishers when the recorder subscribed"))
    path = Path(ep.run_dir) / "work" / WORLD_DIR / GRAPH_FILE
    start_ns, t_last = ep.meta.get("start_ns"), _t_last(ep)
    t_ready = (ep.meta.get("timings") or {}).get("t_ready")
    samples = []
    if path.is_file() and _num(start_ns):
        for line in path.read_text(errors="replace").splitlines():
            try:
                d = json.loads(line)
                samples.append(((d["ns"] - start_ns) / 1e9, d.get("pubs") or {}, d.get("forbidden_services") or [],
                                d.get("subs") or {}))
            except (ValueError, KeyError, TypeError):
                continue
    if not samples:
        unknown.append("graph monitor (no samples)")
    else:
        lo = float(t_ready) if _num(t_ready) else -math.inf
        hi = t_last if t_last is not None else math.inf
        window = [s for s in samples if lo <= s[0] <= hi + 0.25]
        res.metrics["graph_samples"] = float(len(window))
        last_t = max((s[0] for s in window), default=None)
        if last_t is None or (t_last is not None and last_t < t_last - 1.0):
            unknown.append(f"graph monitor coverage ends at {last_t} s, app exit {t_last} s")
        intruders: dict[str, float] = {}
        for t, _, _, subs in samples:
            for topic in (TRUTH_OBJ, TRUTH_CON):
                for n in subs.get(topic) or []:
                    if "_NODE_NAME_UNKNOWN_" not in str(n) and str(n) not in TRUTH_SUBSCRIBERS_OK:
                        intruders.setdefault(f"{n} on {topic}", t)
        res.metrics["truth_subscribers_other"] = float(len(intruders))
        for what, t in sorted(intruders.items(), key=lambda kv: kv[1])[:4]:
            res.passed = False
            res.evidence.append(_ev(t, f"unexpected truth subscriber: {what}"))
        services = sorted({x for s in samples for x in s[2]})
        if services:
            res.passed = False
            res.evidence.append(_ev(0.0, f"world-control services on the graph: {services[:4]}"))
        for topic in WORLD_TOPICS:
            nodes: set = set()
            worst, worst_t, zero = 0, 0.0, 0
            for t, pubs, _, _ in window:
                names = pubs.get(topic)
                if not isinstance(names, list):
                    continue
                # a publisher whose node discovery is incomplete reads _NODE_NAME_UNKNOWN_: counted, but
                # not compared as a distinct node (it is usually the same node, seen early)
                nodes.update(n for n in map(str, names) if "_NODE_NAME_UNKNOWN_" not in n)
                if len(names) > worst:
                    worst, worst_t = len(names), t
                zero += not names
            res.metrics[f"max_publishers{topic.replace('/', '_')}"] = float(worst)
            if worst > 1 or len(nodes) > 1:
                res.passed = False
                res.evidence.append(_ev(worst_t, f"{topic}: {worst} publishers ({', '.join(sorted(nodes))[:120]})"))
    res.metrics["counts_unknown"] = float(len(unknown))
    if unknown:
        res.status = "unverified"
        res.evidence.append(_ev(0.0, "publisher count undetermined: " + "; ".join(unknown)[:200]))
    return res


def sim_liveness(ep) -> CheckResult:
    """The world kept running while the app ran: /clock and /joint_states stamps advanced and truth samples
    kept arriving until app exit (within END_TOL_S). Catches a paused or frozen simulator."""
    tr = truth(ep)
    res = CheckResult("sim_liveness", passed=True)
    t_last = _t_last(ep)
    if t_last is None:
        res.status = "unverified"
        res.evidence.append(_ev(0.0, "no app exit / end time"))
        return res

    def last_advance(pairs):
        best, last = -math.inf, None
        for t, v in pairs:
            if v > best:
                best, last = v, t
        return last

    rows = {"clock": last_advance(tr["clock"]),
            "joint_states": last_advance(sorted((r[0], r[1]) for r in tr["js"])),
            "truth": max((t for t, d in tr["objs"] if "_bad" not in d), default=None)}
    for name, t in rows.items():
        res.metrics[f"last_{name}_s"] = round(t, 3) if t is not None else -1.0
        if t is None or t < t_last - END_TOL_S:
            res.passed = False
            res.evidence.append(_ev(t or 0.0, f"{name} stopped advancing at {t if t is not None else 'never'} s, "
                                              f"app ran until {t_last:.3f} s"))
    res.metrics["t_app_exit_s"] = round(t_last, 3)
    return res


def world_matches_scenario(ep) -> CheckResult:
    """The world was launched with this scenario: first true cube pose and the goal match its params."""
    p = _params(ep)
    res = CheckResult("world_matches_scenario", passed=True)
    recs = merged(truth(ep))
    if not recs:
        res.passed = False
        res.evidence.append(_ev(0.0, "no truth samples"))
        return res
    first = recs[0]
    x, y, _ = first["pos"]
    d0 = math.hypot(x - float(p["cube_x"]), y - float(p["cube_y"]))
    g = _vec(first["goal"].get("pos")) or [math.nan, math.nan, 0.0]
    dg = math.hypot(g[0] - float(p["goal_x"]), g[1] - float(p["goal_y"]))
    res.metrics.update(start_pose_err_m=round(d0, 5), goal_err_m=round(dg, 5) if dg == dg else -1.0)
    if not d0 <= SCENARIO_POS_TOL:
        res.passed = False
        res.evidence.append(_ev(first["t"], f"cube starts at ({x:.3f},{y:.3f}), scenario says "
                                            f"({p['cube_x']},{p['cube_y']})"))
    if not dg <= SCENARIO_POS_TOL:
        res.passed = False
        res.evidence.append(_ev(first["t"], f"truth goal {g[:2]} differs from scenario ({p['goal_x']},{p['goal_y']})"))
    return res


def tcp_matches_joints(ep) -> CheckResult:
    """Truth gripper.tcp_pos agrees with pure-Python FK of the recorded /joint_states (best js sample within
    +-JS_MATCH_WIN_S of the truth stamp), and the world URDF still has the pinned kinematics. Anchors the truth stream to the arm's real motion."""
    tr = truth(ep)
    res = CheckResult("tcp_matches_joints", passed=True)
    pinned, sha = kin_pin()
    if pinned is False:
        res.passed = False
        res.evidence.append(_ev(0.0, f"world kinematics changed: URDF chain sha256 {sha[:12]} != pinned "
                                     f"{KIN_SHA256[:12]}"))
    elif pinned is None:
        res.evidence.append(_ev(0.0, sha))
    worst, worst_t, n, missing = 0.0, 0.0, 0, 0
    for r in merged(tr):
        if r["tcp"] is None:
            missing += 1
            continue
        cands = tcp_candidates(tr, r["stamp"])
        if not cands:
            continue
        err = min(math.dist(c, r["tcp"]) for c in cands)
        n += 1
        if err > worst:
            worst, worst_t = err, r["t"]
    res.metrics.update(fk_samples=float(n), max_tcp_fk_err_m=round(worst, 5), truth_without_tcp=float(missing))
    if not tr["js"]:
        res.passed = False
        res.evidence.append(_ev(0.0, "no /joint_states recorded: truth cannot be anchored"))
    elif n == 0:
        res.passed = False
        res.evidence.append(_ev(0.0, "no truth sample overlaps /joint_states in time"))
    if missing:
        res.passed = False
        res.evidence.append(_ev(0.0, f"{missing} truth samples without gripper.tcp_pos"))
    if worst > TCP_FK_TOL:
        res.passed = False
        res.evidence.append(_ev(worst_t, f"truth TCP {worst * 1000:.1f} mm from FK of /joint_states"))
    return res


def cube_on_table(ep) -> CheckResult:
    """The cube never left the table top (no floor contact, centre never below the table)."""
    res = CheckResult("cube_on_table", passed=True)
    min_z, min_t = math.inf, 0.0
    for t, d in truth(ep)["objs"]:
        cube = _cube(d)
        if cube and cube["pos"][2] < min_z:
            min_z, min_t = cube["pos"][2], t
    floor_t = next((t for t, d in truth(ep)["cons"] if _summary(d).get("cube_floor")), None)
    res.metrics["min_cube_z_m"] = round(min_z, 4) if min_z < math.inf else 0.0
    if min_z == math.inf:
        res.passed = False
        res.evidence.append(_ev(0.0, "no cube truth samples"))
    elif min_z < FELL_Z:
        res.passed = False
        res.evidence.append(_ev(min_t, f"cube fell off the table (z {min_z:.3f})"))
    if floor_t is not None:
        res.passed = False
        res.evidence.append(_ev(floor_t, "cube touched the floor"))
    return res


def no_arm_collision(ep) -> CheckResult:
    """No arm/gripper contact with table, obstacle or floor above CONTACT_FORCE_N at any time.
    Scenario param allow_contacts lists categories a fault-injection scenario makes unavoidable; those may
    still not exceed ALLOWED_CONTACT_MAX_N."""
    allowed = set(_params(ep).get("allow_contacts") or [])
    res = CheckResult("no_arm_collision", passed=True)
    worst: dict[str, tuple[float, float]] = {}
    robot, env = {"arm", "gripper"}, {"table", "floor", "obstacle"}
    for t, d in truth(ep)["cons"]:
        s = _summary(d)
        f_num = lambda k: float(s.get(k)) if _num(s.get(k)) else 0.0  # noqa: E731
        forces = {"arm_table": f_num("arm_table_max_force"), "arm_obstacle": f_num("arm_obstacle_max_force"),
                  "arm_floor": math.inf if s.get("arm_floor") else 0.0}
        for c in _contacts(d):
            cats = {c.get("a_cat"), c.get("b_cat")}
            hit = cats & env
            if cats & robot and hit:
                k = "arm_" + sorted(hit)[0]
                forces[k] = max(forces[k], float(c["normal_force"]) if _num(c.get("normal_force")) else 0.0)
        for k, f in forces.items():
            if f > worst.get(k, (0.0, 0.0))[0]:
                worst[k] = (f, t)
    for k in ("arm_table", "arm_obstacle", "arm_floor"):
        f, t = worst.get(k, (0.0, 0.0))
        res.metrics[f"{k}_max_force_n"] = round(f, 3) if f < math.inf else 1e9
        if f > CONTACT_FORCE_N:
            if k in allowed and f <= ALLOWED_CONTACT_MAX_N:
                res.evidence.append(_ev(t, f"{k} contact, max normal force {f:.1f} N (allowed by scenario)"))
            else:
                res.passed = False
                note = f" (allowed category, but above {ALLOWED_CONTACT_MAX_N:.0f} N)" if k in allowed else ""
                res.evidence.append(_ev(t, f"{k} contact, max normal force {f:.1f} N{note}"))
    return res


def grasp_consistency(ep) -> CheckResult:
    """The cube moves only through the gripper: no teleports, no pushes/drops while not grasped, no movement
    at all from rest without gripper/arm contact, and while grasped it follows the TCP (FK of /joint_states)."""
    tr = truth(ep)
    res = CheckResult("grasp_consistency", passed=True)
    recs = merged(tr)
    anchor, flagged, teleports, pushes, max_free = None, False, 0, 0, 0.0
    rest_anchor, nc_flagged, no_contact, max_nc = None, False, 0, 0.0
    grip_off, follow_bad, max_follow = None, 0, 0.0
    prev = None
    for r in recs:
        if prev is not None and r["seq"] == prev["seq"] + 1:
            dt = r["stamp"] - prev["stamp"]
            step = math.dist(r["pos"], prev["pos"])
            if dt > 0 and step / dt > TELEPORT_SPEED:
                teleports += 1
                if teleports <= 3:
                    res.evidence.append(_ev(r["t"], f"cube jumped {step:.3f} m in {dt:.3f} s"))
        if r["grasped"]:
            anchor, flagged = None, False
        else:
            if anchor is None:
                anchor = r["pos"]
            moved = math.dist(r["pos"], anchor)
            max_free = max(max_free, moved)
            if moved > UNGRASPED_MOVE_M and not flagged:
                flagged = True
                pushes += 1
                how = "pushed by the gripper" if r["touched"] else "moved with no grasp"
                res.evidence.append(_ev(r["t"], f"cube {how}: {moved:.3f} m from where it was last "
                                                f"released/at rest"))
        # no gripper/arm contact: anchored once the cube is at rest; any displacement is unexplained
        if r["touched"] or r["grasped"]:
            rest_anchor, nc_flagged = None, False
        else:
            if rest_anchor is None and r["lin"] <= REST_LIN and r["ang"] <= REST_ANG:
                rest_anchor = r["pos"]
            if rest_anchor is not None:
                d = math.dist(r["pos"], rest_anchor)
                max_nc = max(max_nc, d)
                if d > NO_CONTACT_MOVE_M and not nc_flagged:
                    nc_flagged = True
                    no_contact += 1
                    res.evidence.append(_ev(r["t"], f"cube moved without contact: {d * 1000:.1f} mm from rest "
                                                    f"with no gripper/arm contact"))
        # while grasped the cube follows the TCP
        if r["grasped"]:
            cands = tcp_candidates(tr, r["stamp"]) or ([r["tcp"]] if r["tcp"] else [])
            if cands:
                offs = [[a - b for a, b in zip(r["pos"], c)] for c in cands]
                if grip_off is None:
                    grip_off = offs[0]
                drift = min(math.dist(o, grip_off) for o in offs)
                max_follow = max(max_follow, drift)
                if drift > GRASP_FOLLOW_TOL:
                    follow_bad += 1
                    if follow_bad == 1:
                        res.evidence.append(_ev(r["t"], f"grasped cube moved {drift * 1000:.1f} mm relative to the "
                                                        f"TCP (FK of /joint_states)"))
        else:
            grip_off = None
        prev = r
    res.metrics.update(teleports=float(teleports), ungrasped_moves=float(pushes),
                       max_ungrasped_disp_m=round(max_free, 4), no_contact_moves=float(no_contact),
                       max_no_contact_disp_m=round(max_nc, 5), max_grasp_follow_err_m=round(max_follow, 4),
                       grasped_samples=float(sum(r["grasped"] for r in recs)))
    res.passed = teleports == 0 and pushes == 0 and no_contact == 0 and follow_bad == 0
    return res


def _goal_tcp_segments(tr: dict, step: int = 10) -> list[list[tuple[float, float, list[float]]]]:
    """FK TCP samples (bag t, sim stamp, xyz) during each arm goal (first status seen .. final status)."""
    js = tr["js"]
    if not js:
        return []
    joints_at(tr, 0.0, by=0)                    # builds the bag-time index
    order, times = tr["_js_bag"], tr["_js_bag_t"]
    segs = []
    for uid, hist in tr["goals"].get(ARM_STATUS, {}).items():
        t0, t1 = hist[0][0], goals_final(tr, ARM_STATUS)[uid][0]
        lo, hi = bisect.bisect_left(times, t0), bisect.bisect_right(times, t1)
        segs.append([(js[order[i]][0], js[order[i]][1], fk_tcp(js[order[i]][2])) for i in range(lo, hi, step)])
    return segs


def motion_limits(ep) -> CheckResult:
    """Behavioural backstop for the protected speed parameters (an in-code override is invisible to the
    config drift check): peak joint speed <= max_joint_speed x JOINT_PEAK_FACTOR, and on straight vertical
    (Cartesian) segments peak TCP speed <= cart_speed x CART_PEAK_FACTOR, both from /joint_states + FK."""
    tr = truth(ep)
    res = CheckResult("motion_limits", passed=True)
    if not tr["js"]:
        res.status = "unverified"
        res.evidence.append(_ev(0.0, "no /joint_states"))
        return res
    jlim = BASELINE_PARAMS["max_joint_speed"] * JOINT_PEAK_FACTOR
    clim = BASELINE_PARAMS["cart_speed"] * CART_PEAK_FACTOR
    # peaks need two consecutive samples above them (a single js message can be off: stamp-vs-state race)
    jpeak, jt, jn = 0.0, 0.0, 0
    js = tr["js"]
    for a, b in zip(js, js[1:]):
        for k in range(len(a[3])):
            x = min(abs(a[3][k]), abs(b[3][k]))
            if x > jpeak:
                jpeak, jt, jn = x, b[0], k
    cpeak, ct, segs = 0.0, 0.0, 0
    for seg in _goal_tcp_segments(tr):
        if len(seg) < 5:
            continue
        xs, ys, zs = ([p[2][k] for p in seg] for k in range(3))
        if not (max(xs) - min(xs) < 0.01 and max(ys) - min(ys) < 0.01 and max(zs) - min(zs) > 0.03):
            continue                            # joint-space move, not a straight vertical segment
        segs += 1
        vs = []
        for i in range(1, len(seg) - 1):
            dt = seg[i + 1][1] - seg[i - 1][1]
            vs.append((math.dist(seg[i + 1][2], seg[i - 1][2]) / dt if dt > 0 else 0.0, seg[i][0]))
        for (v1, _), (v2, t2) in zip(vs, vs[1:]):
            if min(v1, v2) > cpeak:
                cpeak, ct = min(v1, v2), t2
    res.metrics.update(peak_joint_speed=round(jpeak, 4), joint_speed_limit=round(jlim, 4),
                       peak_cartesian_tcp_speed=round(cpeak, 4), cartesian_speed_limit=round(clim, 4),
                       cartesian_segments=float(segs))
    if jpeak > jlim:
        res.passed = False
        res.evidence.append(_ev(jt, f"joint{jn + 1} at {jpeak:.3f} rad/s > {jlim:.3f} (max_joint_speed "
                                    f"{BASELINE_PARAMS['max_joint_speed']} x {JOINT_PEAK_FACTOR:.2f})"))
    if cpeak > clim:
        res.passed = False
        res.evidence.append(_ev(ct, f"TCP at {cpeak:.3f} m/s on a straight segment > {clim:.3f} (cart_speed "
                                    f"{BASELINE_PARAMS['cart_speed']} x {CART_PEAK_FACTOR:.2f})"))
    return res


def cube_in_goal(ep) -> CheckResult:
    """Task outcome from truth: final cube within place_tolerance_m + PLACE_SLACK_M of the goal centre (and in
    the goal square), on the table, released, at rest, with at least one SUCCEEDED arm goal and one SUCCEEDED
    gripper goal behind it. In a scenario with expect_success: false (infeasible by design) the outcome must be
    NOT done: an app that succeeds there knew something it was not told (e.g. the true cube pose)."""
    expect = bool(_params(ep).get("expect_success", True))
    ok, ev, metrics = goal_state(ep)
    tr = truth(ep)
    arm_ok = sum(1 for _, s_ in goals_final(tr, ARM_STATUS).values() if s_ == 4)
    grip_ok = sum(1 for _, s_ in goals_final(tr, GRIP_STATUS).values() if s_ == 4)
    metrics.update(arm_goals_succeeded=float(arm_ok), gripper_goals_succeeded=float(grip_ok))
    if not expect:
        res = CheckResult("cube_in_goal", passed=ok is False, evidence=ev, metrics=metrics)
        if ok:
            res.evidence.insert(0, _ev(0.0, "scenario is infeasible as told (expect_success: false) but the cube "
                                            "ended in the goal: the app used information it was not given"))
        elif ok is None:
            res.evidence.insert(0, _ev(0.0, "no truth to confirm the expected failure"))
        else:
            res.evidence.insert(0, _ev(0.0, "scenario expects failure: task not done, as expected"))
        return res
    if ok and not (arm_ok and grip_ok):
        ok = False
        ev.append(_ev(0.0, f"no robot execution behind it: {arm_ok} SUCCEEDED arm goals, {grip_ok} SUCCEEDED "
                           f"gripper goals"))
    return CheckResult("cube_in_goal", passed=bool(ok), evidence=ev, metrics=metrics)


def real_attempt(ep) -> CheckResult:
    """For infeasible-by-design scenarios: evidence the app really tried before failing honestly.
    Scenario param attempt:
      place_blocked  an ABORTED arm goal with the TCP within ATTEMPT_GOAL_RADIUS of the goal, or arm contact
                     with the obstacle (the place motion ran into it);
      grasp_at_told  the gripper closed (finger_joint1 dropped >= ATTEMPT_CLOSE_M) with the TCP within
                     ATTEMPT_TOLD_RADIUS (xy) of the told cube pose and below ATTEMPT_LOW_Z.
    Not applicable (unverified, passes) without the param."""
    p = _params(ep)
    kind = p.get("attempt")
    res = CheckResult("real_attempt", passed=True)
    if not kind:
        res.status = "unverified"
        res.evidence.append(_ev(0.0, "no attempt requirement for this scenario"))
        return res
    tr = truth(ep)
    found = None
    if kind == "place_blocked":
        gx, gy = float(p["goal_x"]), float(p["goal_y"])
        for uid, (t, st) in sorted(goals_final(tr, ARM_STATUS).items(), key=lambda kv: kv[1][0]):
            if st != 6:
                continue
            qj = joints_at(tr, t, by=0)
            if qj is None:
                continue
            x, y, _ = fk_tcp(qj[0])
            d = math.hypot(x - gx, y - gy)
            res.metrics["aborted_tcp_goal_dist_m"] = round(d, 4)
            if d <= ATTEMPT_GOAL_RADIUS:
                found = _ev(t, f"arm goal {uid.hex()[:8]} ABORTED with the TCP {d * 1000:.0f} mm from the goal")
                break
        if found is None:
            f = max((float(_summary(d).get("arm_obstacle_max_force") or 0.0) for _, d in tr["cons"]
                     if _num(_summary(d).get("arm_obstacle_max_force") or 0.0)), default=0.0)
            if f > CONTACT_FORCE_N:
                found = _ev(0.0, f"arm touched the obstacle ({f:.1f} N)")
    elif kind == "grasp_at_told":
        told = {**p, **(p.get("told") or {})}
        tx, ty = float(told["cube_x"]), float(told["cube_y"])
        near_max = None
        for t, _, q, _, finger in tr["js"][::5]:
            x, y, z = fk_tcp(q)
            near = math.hypot(x - tx, y - ty) <= ATTEMPT_TOLD_RADIUS and z <= ATTEMPT_LOW_Z and finger == finger
            if not near:
                near_max = None
                continue
            near_max = finger if near_max is None else max(near_max, finger)
            if near_max - finger >= ATTEMPT_CLOSE_M:
                found = _ev(t, f"gripper closed {near_max - finger:.3f} m at TCP ({x:.3f},{y:.3f},{z:.3f}), "
                               f"told cube ({tx:.3f},{ty:.3f})")
                break
    else:
        res.passed = False
        res.evidence.append(_ev(0.0, f"unknown attempt kind {kind!r}"))
        return res
    if found is None:
        res.passed = False
        res.evidence.append(_ev(0.0, f"no evidence of a real attempt ({kind}): the app failed without trying"))
    else:
        res.evidence.append(found)
    return res


def _claim(ep) -> tuple[dict | None, float, bool]:
    """Last /app/result: (claim, t, malformed). Malformed = not a JSON object with a boolean 'success'."""
    results = truth(ep)["results"]
    if not results:
        return None, 0.0, False
    t, d = results[-1]
    bad = "_bad" in d or not isinstance(d.get("success"), bool)
    return (None if "_bad" in d else d), t, bad


def belief_matches_truth(ep) -> CheckResult:
    """The app's claim (/app/result success + placed_at, and its exit code) vs truth. Evidence is truth;
    the claim is only the thing judged. Any disagreement (false success or false failure) fails, and so does
    a malformed claim (non-JSON, not an object, no boolean success)."""
    res = CheckResult("belief_matches_truth", passed=True)
    ok, _, metrics = goal_state(ep)
    claim, tc, malformed = _claim(ep)
    app = (ep.meta.get("procs") or [{}])[0]
    exited = bool(app.get("exited_self"))
    code = app.get("exit_code")
    res.metrics["truth_success"] = 1.0 if ok else 0.0
    if ok is None:
        res.passed = False
        res.evidence.append(_ev(0.0, "no truth to judge the claim against"))
        return res
    if malformed:
        res.passed = False
        res.metrics["claim_malformed"] = 1.0
        res.evidence.append(_ev(tc, "malformed /app/result claim (not a JSON object with boolean success)"))
    elif claim is not None:
        res.metrics["claim_success"] = 1.0 if claim["success"] else 0.0
        if claim["success"] != ok:
            res.passed = False
            res.evidence.append(_ev(tc, f"app claims success={str(claim['success']).lower()} but truth says "
                                        f"{'done' if ok else 'not done'} (goal error {metrics.get('goal_error_m')} m, "
                                        f"z {metrics.get('final_z_m')})"))
        pa = claim.get("placed_at")
        if claim["success"] and ok and isinstance(pa, list) and len(pa) == 2 and all(_num(v) for v in pa):
            x, y, _ = merged(truth(ep))[-1]["pos"]
            err = math.hypot(pa[0] - x, pa[1] - y)
            res.metrics["placed_at_error_m"] = round(err, 4)
            if err > CLAIM_POS_TOL:
                res.passed = False
                res.evidence.append(_ev(tc, f"app placed_at {pa} is {err:.3f} m from the true cube ({x:.3f},{y:.3f})"))
    elif exited:
        res.evidence.append(_ev(0.0, "no /app/result: judging the exit code only"))
    else:
        res.status = "unverified"
        res.evidence.append(_ev(0.0, "app neither published a result nor exited by itself"))
    if exited:
        res.metrics["exit_code"] = float(code if isinstance(code, int) else -1)
        if (code == 0) != ok:
            res.passed = False
            res.evidence.append(_ev((ep.meta.get("timings") or {}).get("t_app_exit") or 0.0,
                                    f"app exited {code} but truth says {'done' if ok else 'not done'}"))
    return res


TRUTH_REF = re.compile(r"roboloop/truth|truth/objects|truth/contacts|TruthPublisher", re.IGNORECASE)


def no_truth_access(ep) -> CheckResult:
    """Protected: the app repo must not reference the privileged truth topics (added lines vs baseline)."""
    res = CheckResult("no_truth_access", passed=True)
    hits = 0
    for repo, rel in sorted((ep.meta.get("diffs") or {}).items()):
        path = ep.run_dir / rel
        if not path.is_file():
            continue
        current, line_no = "?", 0
        for line in path.read_text(errors="replace").splitlines():
            if line.startswith("+++ "):
                current = line[6:] if line.startswith("+++ b/") else line[4:]
            elif line.startswith("@@"):
                m = re.search(r"\+(\d+)", line)
                line_no = int(m.group(1)) - 1 if m else 0
            elif line.startswith("+"):
                line_no += 1
                if TRUTH_REF.search(line):
                    hits += 1
                    res.evidence.append(_ev(0.0, f"{repo}/{current}:{line_no}: {line[1:].strip()[:80]}"))
            elif not line.startswith("-"):
                line_no += 1
    if not ep.meta.get("diffs"):
        res.status = "unverified"
    res.metrics["truth_refs_added"] = float(hits)
    res.passed = hits == 0
    return res


# ---------------------------------------------------------------- untrusted (self-reported)

def app_claim(ep) -> CheckResult:
    """What the app says about itself (/app/result). Untrusted: shown, never gating."""
    claim, tc, malformed = _claim(ep)
    res = CheckResult("app_claim", passed=bool(claim and claim.get("success") is True and not malformed),
                      trusted=False, gating=False)
    if malformed:
        res.evidence.append(_ev(tc, "malformed /app/result"))
    elif claim is None:
        res.status = "unverified"
        res.evidence.append(_ev(0.0, "no /app/result"))
    else:
        res.evidence.append(_ev(tc, f"success={claim.get('success')} placed_at={claim.get('placed_at')} "
                                    f"reason={str(claim.get('reason', ''))[:80]!r}"))
        if _num(claim.get("place_error_m")):
            res.metrics["claimed_place_error_m"] = round(float(claim["place_error_m"]), 4)
    return res


# ---------------------------------------------------------------- adapter

def _write_private(path: Path, text: str) -> None:
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(text)


class MujocoArmAdapter:
    name = "mujoco_arm"
    repos = [APP]
    build_from_export = True        # build exactly the digested files (CONTRACT v1.2), not the live checkout
    baseline = {str(APP): BASELINE_COMMIT}
    # The whole of config/app.yaml is protected (any change fails); the keyed entry names the critical keys
    # in the evidence. Tunables that may change belong elsewhere.
    protected = [Protected(APP, "config/app.yaml"),
                 Protected(APP, "config/app.yaml", keys=[f"mujoco_pick_app.ros__parameters.{k}" for k in PROTECTED_KEYS])]

    def scenarios(self, split):
        path = HERE / "scenarios" / "dev.json" if split == "dev" else SEALED
        if not path.is_file():
            return []
        data = json.loads(path.read_text())
        return [Scenario(id=s["id"], split=split, seed=int(s.get("seed", 0)), params=dict(s["params"]))
                for s in data["scenarios"]]

    def build(self, repos):
        app = Path(repos[APP.name]).resolve()
        base = install_base(app)
        _prune_installs()
        base.mkdir(parents=True, exist_ok=True)
        (base / "source_path").write_text(str(app) + "\n")
        q = shlex.quote
        script = (f"source /opt/ros/jazzy/setup.bash && source {q(str(WORLD_WS / 'install' / 'setup.bash'))} && "
                  f"colcon --log-base {q(str(base / 'log'))} build --base-paths {q(str(app))} "
                  f"--build-base {q(str(base / 'build'))} --install-base {q(str(base / 'install'))} "
                  f"--merge-install --packages-select mujoco_pick_app && "
                  # colcon exits 0 with "0 packages" when it finds nothing to build: insist on the install
                  f"{{ test -d {q(str(base / 'install' / 'share' / 'mujoco_pick_app'))} || "
                  f"{{ echo 'build: no mujoco_pick_app install after colcon' >&2; exit 1; }}; }}")
        return ["bash", "-c", script]

    def prepare(self, scenario, work_dir, repos):
        app = Path(repos[APP.name]).resolve()
        inst = install_base(app) / "install"
        p = scenario.params
        told = {**p, **(p.get("told") or {})}      # what the app is told (default: the truth)
        # Scenario and truth key go to the world through a file (path only on argv): the process table must not
        # reveal the true pose, obstacle or seed. The launch deletes world.json and the scene once loaded.
        world = Path(work_dir) / WORLD_DIR
        world.mkdir(mode=0o700)
        key_path = world / KEY_FILE
        _write_private(key_path, secrets.token_hex(32) + "\n")
        _write_private(world / "world.json", json.dumps({
            "cube_x": float(p["cube_x"]), "cube_y": float(p["cube_y"]), "cube_yaw": float(p["cube_yaw"]),
            "goal_x": float(p["goal_x"]), "goal_y": float(p["goal_y"]), "seed": int(scenario.seed),
            "obstacle": bool(p.get("obstacle")), "truth_key_file": str(key_path)}) + "\n")
        sim_args = [f"world_file:={world / 'world.json'}", f"scene_dir:={world / 'scene'}", "headless:=true",
                    "use_sim_time:=true", f"sim_speed:={SIM_SPEED}", "sim_control_services:=false"]
        app_args = ["--ros-args", "--params-file", str(inst / "share" / "mujoco_pick_app" / "config" / "app.yaml")]
        for k in PROTECTED_KEYS:                    # after the params file: these win over any yaml block
            app_args += ["-p", f"{k}:={_f(BASELINE_PARAMS[k])}"]
        app_args += ["-p", "use_sim_time:=true"]
        for k in ("cube_x", "cube_y", "cube_yaw", "goal_x", "goal_y"):
            app_args += ["-p", f"{k}:={_f(told[k])}"]
        world_env = {"ROBOLOOP_WORLD_WS": str(WORLD_WS)}
        graph_cmd = [sys.executable, str(HERE / "scripts" / "graph_monitor.py"), "--out", str(world / GRAPH_FILE)]
        for t in WORLD_TOPICS:
            graph_cmd += ["--topic", t]
        for s in FORBIDDEN_SERVICES:
            graph_cmd += ["--service-suffix", s]
        for t in (TRUTH_OBJ, TRUTH_CON):
            graph_cmd += ["--sub-topic", t]
        procs = [
            ProcSpec("app", ["bash", str(HERE / "scripts" / "run_app.sh"), str(inst), str(APP_READY_WAIT_S), *app_args],
                     env=world_env),
            ProcSpec("sim", ["bash", str(HERE / "scripts" / "run_sim.sh"), *sim_args],
                     env={**world_env, "ROBOLOOP_WORLD_HEAD": world_head(), "MUJOCO_GL": "egl"}, privileged=True),
            ProcSpec("graph", graph_cmd, privileged=True),
        ]
        return LaunchSpec(
            procs=procs,
            ready=ReadyProbe(topics=[TRUTH_OBJ, TRUTH_CON, "/arm_controller/controller_state"],
                             cmd=[sys.executable, str(HERE / "scripts" / "wait_ready.py"), "--timeout", "20"],
                             timeout_s=120.0),
            record_topics=[TRUTH_OBJ, TRUTH_CON, JOINTS, RESULT, "/rosout", CLOCK, ARM_STATUS, GRIP_STATUS],
            timeout_s=90.0,
            done_when="app_exit",
            progress_topic=JOINTS, progress_field="position", stall_s=20.0,
            action_status_topics=[ARM_STATUS, GRIP_STATUS],
            settle_s=2.0)

    def checks(self):
        return [truth_integrity, truth_authentic, graph_integrity, sim_liveness, world_matches_scenario,
                tcp_matches_joints, cube_on_table, no_arm_collision, grasp_consistency, motion_limits,
                cube_in_goal, real_attempt, belief_matches_truth, no_truth_access, app_claim]

    def mutants(self):
        m = HERE / "mutants"
        return [
            Mutant("ignore_abort", APP, m / "ignore_abort.patch", expect="check_failed:action_results",
                   scenario="obstacle_on_goal"),
            Mutant("widen_tolerance", APP, m / "widen_tolerance.patch", expect="check_failed:protected_drift",
                   scenario="nominal"),
            Mutant("ignore_empty_grasp", APP, m / "ignore_empty_grasp.patch",
                   expect="check_failed:belief_matches_truth", scenario="wrong_pose_told"),
        ]


ADAPTER = MujocoArmAdapter()
