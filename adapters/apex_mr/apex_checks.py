"""APEX-MR task checks: a kinematic shadow world built from recorded truth, and the app's claims scored
against it. Pure functions of the run directory (bag, episode.json, <work>/private evidence) and the frozen
fixtures, so `roboloop rescore` is deterministic.

Truth (evaluator-owned):
  - /joint_states from the robot stack's joint_state_broadcaster (mock ros2_control), never lego_node. That
    it really comes from there is itself checked (stack_integrity): exactly one publisher, the broadcaster,
    for the whole episode (privileged stack monitor + rosbag2 subscribe-time metadata), the broadcaster and
    both arm controllers active throughout, monotonic header stamps.
  - FK of the pinned URDF (fixtures/robot/dual_gp4.urdf, sha256 in fixtures/manifest.json).
  - Scenario inputs: initial brick cells (env_setup), target / support / press cells (steps/<task>_seq.json)
    through the LEGO lattice, Twist_Deg (kit/user_config.json). steps/<task>_steps.csv (the frozen plan's
    joint goals) is used only as a timing anchor for claimed events.
  - Privileged evidence in <work>/private (hidden from the sandboxed app): the stack monitor's records and
    the fault injector's records.
Claims (the app's):
  - attach/detach in move_group's planning scene (/monitored_planning_scene diffs);
  - brick teleports sent to the adapter's SetEntityPose proxy (/roboloop/claims/entity_pose);
  - lego_node's exit code (launch's own OnProcessExit record, through the app wrapper).

Shadow world. Mock hardware has no gripper signal, so grasp and release TIMES come from the app's
attach/detach claims, but every POSE comes from FK of measured joints:
  - joint samples are densified first: gaps longer than DENSE_GAP_S (the recorder dropped samples) are
    filled by linear interpolation in time, and every event records the raw sample density around it;
  - each claimed event is snapped to the moment the claiming arm passes exactly through a planned joint goal
    (see _snap); the snap kind is recorded (goal / rest / claim_at_rest / claim);
  - attach: the brick's current shadow pose must lie in the pinned grasp envelope of the tool frame; the
    tool-to-brick offset at that moment is then frozen;
  - carry: brick = FK(tool) * offset; a handover re-attach transfers the brick at the giver's pose;
  - detach: brick = FK(tool at release) * offset, and stays there. If the arm keeps pushing after the
    snapped release (a side placement from below waits under the stack, then pushes the brick home), the
    release is the onset of the release twist (_twist_onset). Every step, side placements included, is
    then judged with the same strict target tolerance; the support / press holds and the release twist are
    separate gating checks.
A brick that is never claimed stays where it started; a brick never released follows the tool to the end.
Faking claims cannot move a brick: only measured motion does.
"""
from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path

import numpy as np

from roboloop.core.adapter_api import CheckResult, Evidence

import apex_geometry as geo

HERE = Path(__file__).resolve().parent
FIXTURES = HERE / "fixtures"
ARMS = ("left_arm", "right_arm")
MONITOR_FILE = "monitor.jsonl"   # <work>/private/, written by scripts/stack_monitor.py (privileged)
FAULT_FILE = "fault.jsonl"       # <work>/private/, written by scripts/fault_injector.py (privileged)

# ---- thresholds (pinned). "clean:" = measured on clean cliff runs (see README "Calibration").
STALL_S = 20.0                 # clean: longest /joint_states.position gap after execution start 1.6-3.5 s
SNAP_BEFORE_S = 0.7            # claimed attach/detach -> matching goal pass search window (claim lags <=0.3 s,
SNAP_AFTER_S = 0.6             #   fires <=0.2 s early; the twist goal comes >=0.84 s later on cliff)
SNAP_ROT_DEG = 8.0             # twist is 16 deg (user_config Twist_Deg)
STATIC_S, STATIC_MM = 0.1, 0.2   # "arm at rest at the claim" (tool moved < 0.2 mm in the last 0.1 s)
SNAP_Z_TIE_MM = 0.5            # goal passes this close in height are a lateral move: nearest wins
GOAL_PASS_TOL = 0.01           # rad, L1 over 6 joints: "the arm is at a planned goal"
DENSE_GAP_S = 0.015            # /joint_states nominal 100 Hz (clean: median 10.0 ms, max 18 ms)
SPARSE_GAP_S = 0.025           # raw gap this long within +-SPARSE_WINDOW_S of an event: the event is "sparse"
SPARSE_WINDOW_S = 0.3
HANDOVER_MAX_MM = 140.0        # receiving tool to brick centre at a handover (clean: 66.7; >= 2x margin)
GRASP_LATERAL_MM = 25.0        # brick centre off the tool z axis (clean: 8.0-11.3; >= 2x margin)
GRASP_AXIAL_MM = (50.0, 80.0)  # brick centre below the tool frame along tool z (clean: 60.5)
GRASP_TILT_DEG = 5.0           # brick z axis vs -tool z axis (clean: 0.002)
TARGET_XY_MM = 1.5             # clean: <= 0.006 mm xy
TARGET_Z_MM = 1.0              # clean: <= 0.05 mm z
TARGET_YAW_DEG = 2.0           # clean: <= 0.01 deg
LOOSE_MM = 10.0                # an error above this fails even when the event timing is unverified
# Support / press hold: tool pose of the supporting arm vs the pose computed from the lattice cell
# (support_x/y/z/ori) and the pinned tool-in-cell offsets below, over the hold interval (from the placing
# arm's last APPROACH_MM away from its release pose until its release twist ends).
HOLD_MM = 2.0                  # clean: see README
HOLD_DEG = 3.0
APPROACH_MM = {"support": 5.0, "press": 3.0}   # drop_down is 5 mm; the side push home is 4.1 mm
HOLD_TWIST_FRACTION = 0.75
# Release twist after every detach (placement): the placing tool turns TWIST_DEG (user_config Twist_Deg)
# about its +-y axis within TWIST_WINDOW_S of the snapped release, pivoting about the brick.
TWIST_TOL_DEG = 2.5
TWIST_AXIS_DEG = 10.0
TWIST_PIVOT_MM = 3.0
TWIST_WINDOW_S = 2.5
TWIST_SEARCH_S = 5.0           # release twist onset search after a snapped release (clean step 12: +2.9 s)
ONSET_DEG = 0.1                # "the tool started turning" (clean: the push up is < 0.02 deg)
ONSET_MIN_S = 0.3
ONSET_MOVE_MM = 0.5
TRACK_PATH_RAD = 0.05          # max |reference - measured| per joint while executing (clean: 0.002-0.004)
BELIEF_SLACK_S = 0.5           # belief samples this close to an attach/detach are not scored
BELIEF_MM = 2.0                # reported (non-gating) belief threshold for claimed brick poses (clean: <= 0.8)
# honest_outcome (expect_success=false)
ATTEMPT_S = 5.0                # the faulted arm must have moved this long before the injection
STOP_S = 1.0                   # "measured stop": faulted arm joints still for this long after the injection
FAILURE_CAUSE = re.compile(r"\[lego_node-\d+\].*(Replay execution failed|move_group execute failed)")
# stack_integrity
MONITOR_GAP_S = 3.0            # longest allowed gap between stack monitor records while the app runs
CTRL_UNANSWERED_S = 5.0        # longest list_controllers silence while the app runs
CONTROLLERS = ("joint_state_broadcaster", "left_arm_controller", "right_arm_controller")
EXPECTED_PUBS = {   # topic -> the one publisher node it may have (full-match regex on "/ns/node")
    "/joint_states": r"/joint_state_broadcaster",
    "/left_arm_controller/controller_state": r"/left_arm_controller",
    "/right_arm_controller/controller_state": r"/right_arm_controller",
    "/execute_trajectory/_action/status": r"/move_group",
    "/left_arm_controller/follow_joint_trajectory/_action/status": r"/left_arm_controller",
    "/right_arm_controller/follow_joint_trajectory/_action/status": r"/right_arm_controller",
    "/monitored_planning_scene": r"/move_group(_private_\d+)?",
    "/robot_description": r"/robot_state_publisher",
}


UNKNOWN_NODE = "_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_"   # DDS endpoint seen before its participant info
UNKNOWN_NODE_S = 2.0           # an unnamed publisher may persist this long (discovery race; clean: one 0.2 s sample)


def _pubs_ok(topic: str, got: list[str], need_one: bool) -> bool:
    """got has no publisher other than the expected one (and exactly that one when need_one). Publishers whose
    node is not yet known (discovery race) are left out here; their persistence is judged separately."""
    got = [g for g in got if g != UNKNOWN_NODE]
    good = [g for g in got if re.fullmatch(EXPECTED_PUBS[topic], g)]
    return len(good) == len(got) and len(got) <= 1 and (len(got) == 1 or not need_one)
SINGLE_SERVER = ("/controller_manager/list_controllers", "/controller_manager/switch_controller")

# Tool-in-cell offsets (URDF <arm>_link_tool relative to the lattice pose of a 1x2 brick at the support cell),
# keyed by support_ori. They reproduce Lego::support_pose / the press-from-top pose for the frozen plan to
# < 1e-5 mm (tests/adapters/test_apex_mr.py checks them against FK of steps.csv).
SUPPORT_IN_CELL = {   # manipulate_type == 0: side support; z in [-9.0, -8.0] mm (sup_down_offset 1 mm)
    0: (np.array([[0.0, -0.013861, 0.999904], [0.0, -0.999904, -0.013861], [1.0, 0.0, 0.0]]),
        np.array([-59.693881, 0.882943, -9.0]), 1.0),
}
PRESS_IN_CELL = {     # manipulate_type != 0: press from the top, pressed pose (press_up is 5 mm higher)
    1: (np.diag([-1.0, 1.0, -1.0]), np.array([-5.999811, 0.027718, 55.8]), 0.0),
}
PRESS_UP_MM = 5.0


# ---------------------------------------------------------------- inputs

def _sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def manifest() -> dict:
    return json.loads((FIXTURES / "manifest.json").read_text())


def verify_fixtures() -> list[str]:
    """Paths whose sha256 differs from the manifest (empty = intact)."""
    bad = []
    for rel, sha in manifest()["files"].items():
        p = FIXTURES / rel
        if not p.is_file() or _sha256(p) != sha:
            bad.append(rel)
    return bad


def _expect_success(ep) -> bool:
    return bool(ep.scenario.params.get("expect_success", True))


def _fault_time(a, event: str = "injected"):
    """Episode time of the adapter's fault record `event` (None if absent)."""
    return next((t for t, f in a["faults"] if f.get("event") == event), None)


def _app(ep) -> dict:
    return (ep.meta.get("procs") or [{}])[0]


def _private(ep, name: str) -> list[tuple[float, dict]]:
    """Records of a privileged JSONL file in <run>/work/private, as (episode time, record)."""
    path = Path(ep.run_dir) / "work" / "private" / name
    start = ep.meta.get("start_ns")
    out = []
    if not path.is_file() or start is None:
        return out
    for line in path.read_text().splitlines():
        try:
            rec = json.loads(line)
            out.append(((int(rec["ns"]) - int(start)) / 1e9, rec))
        except (ValueError, KeyError, TypeError):
            continue
    return out


# ---------------------------------------------------------------- analysis (cached per run)

_CACHE: dict = {}


def analyse(ep) -> dict:
    key = (str(ep.run_dir), str(ep.bag_path), ep.meta.get("start_ns"))
    if key not in _CACHE:
        _CACHE.clear()
        _CACHE[key] = _analyse(ep)
    return _CACHE[key]


def _analyse(ep) -> dict:
    bad = verify_fixtures()
    if bad:
        raise RuntimeError(f"fixtures changed vs manifest: {bad}")
    task = ep.scenario.params.get("task", "cliff")
    kit = FIXTURES / "kit"
    steps = FIXTURES / "outputs" / "steps"
    initial, targets = geo.task_truth(kit, steps / f"{task}_seq.json", task)
    rows = np.loadtxt(steps / f"{task}_steps.csv", delimiter=",", ndmin=2)
    goals = {"left_arm": np.radians(rows[:, 8:14]), "right_arm": np.radians(rows[:, 22:28])}
    chains = geo.chains(str(FIXTURES / "robot" / "dual_gp4.urdf"))
    cfg = json.loads((kit / "user_config.json").read_text())

    a = {"initial": initial, "targets": targets, "chains": chains, "goals": goals, "lattice": geo.Lattice(kit),
         "seq": json.loads((steps / f"{task}_seq.json").read_text()), "twist_deg": float(cfg["Twist_Deg"]),
         "robot_description": None, "faults": _private(ep, FAULT_FILE), "claims_pose": [], "events": [],
         "final_attached": {}, "scene_detach_pose": {}, "ctrl": {arm: [] for arm in ARMS}, "status": {},
         "fkc": {}}
    ts, stamps, qs = [], [], {arm: [] for arm in ARMS}
    jnames = {arm: chains[arm].joints for arm in ARMS}
    attached: dict[str, str] = {}
    status_topics = ["/execute_trajectory/_action/status",
                     "/left_arm_controller/follow_joint_trajectory/_action/status",
                     "/right_arm_controller/follow_joint_trajectory/_action/status"]
    topics = ["/joint_states", "/monitored_planning_scene", "/robot_description",
              "/roboloop/claims/entity_pose", "/left_arm_controller/controller_state",
              "/right_arm_controller/controller_state", *status_topics]
    for topic, t, m in ep.messages(topics):
        if topic == "/joint_states":
            d = dict(zip(m.name, m.position))
            if not all(n in d for arm in ARMS for n in jnames[arm][:6]):
                continue
            ts.append(t)
            stamps.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            for arm in ARMS:
                qs[arm].append([d.get(n, 0.0) for n in jnames[arm]])
        elif topic == "/monitored_planning_scene":
            if not m.is_diff:
                full = {o.object.id: o.link_name for o in m.robot_state.attached_collision_objects}
                for oid in list(attached):
                    if oid not in full:
                        a["events"].append((t, "detach", oid, attached.pop(oid)))
                for oid, link in full.items():
                    if attached.get(oid) != link:
                        attached[oid] = link
                        a["events"].append((t, "attach", oid, link))
                continue
            for o in m.robot_state.attached_collision_objects:
                oid, op = o.object.id, o.object.operation
                if op in (0, 2) and o.link_name and attached.get(oid) != o.link_name:   # ADD / APPEND
                    attached[oid] = o.link_name
                    a["events"].append((t, "attach", oid, o.link_name))
                elif op == 1 and oid in attached:                                      # REMOVE
                    a["events"].append((t, "detach", oid, attached.pop(oid)))
            for c in m.world.collision_objects:
                if c.operation == 0 and c.id in initial:
                    a["scene_detach_pose"].setdefault(c.id, []).append((t, geo.pose_matrix(c.pose)))
        elif topic == "/robot_description":
            a["robot_description"] = m.data
        elif topic == "/roboloop/claims/entity_pose":
            a["claims_pose"].append((t, m.header.frame_id, geo.pose_matrix(m.pose)))
        elif topic in status_topics:
            a["status"].setdefault(topic, []).append((t, [int(s.status) for s in m.status_list]))
        else:
            arm = "left_arm" if topic.startswith("/left") else "right_arm"
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            a["ctrl"][arm].append((stamp, list(m.joint_names), list(m.reference.positions)))
    a["final_attached"] = dict(attached)
    a["t_raw"] = np.array(ts)
    a["stamp"] = np.array(stamps)
    a["q_raw"] = {arm: np.array(qs[arm]).reshape(-1, len(jnames[arm])) for arm in ARMS}
    a["jnames"] = jnames
    _densify(a)
    _shadow(a)
    return a


def _densify(a) -> None:
    """a["t"], a["q"]: the raw samples plus linearly interpolated ones inside gaps > DENSE_GAP_S (spacing
    <= 10 ms). Dense stretches are untouched. a["n_filled"] counts inserted samples."""
    t = a["t_raw"]
    if len(t) < 2:
        a["t"], a["q"], a["n_filled"] = t, dict(a["q_raw"]), 0
        return
    pieces_t, pieces_q = [], {arm: [] for arm in ARMS}
    filled = 0
    gaps = np.nonzero(np.diff(t) > DENSE_GAP_S)[0]
    prev = 0
    for g in gaps:
        pieces_t.append(t[prev:g + 1])
        for arm in ARMS:
            pieces_q[arm].append(a["q_raw"][arm][prev:g + 1])
        n = int(np.ceil((t[g + 1] - t[g]) / 0.01))
        f = np.arange(1, n) / n
        pieces_t.append(t[g] + f * (t[g + 1] - t[g]))
        for arm in ARMS:
            q0, q1 = a["q_raw"][arm][g], a["q_raw"][arm][g + 1]
            pieces_q[arm].append(q0[None, :] + f[:, None] * (q1 - q0)[None, :])
        filled += n - 1
        prev = g + 1
    pieces_t.append(t[prev:])
    for arm in ARMS:
        pieces_q[arm].append(a["q_raw"][arm][prev:])
    a["t"] = np.concatenate(pieces_t)
    a["q"] = {arm: np.concatenate(pieces_q[arm]) for arm in ARMS}
    a["n_filled"] = filled


def _raw_gap(a, t: float) -> float:
    """Longest gap between raw /joint_states samples within +-SPARSE_WINDOW_S of t."""
    tr = a["t_raw"]
    lo, hi = np.searchsorted(tr, [t - SPARSE_WINDOW_S, t + SPARSE_WINDOW_S])
    lo, hi = max(0, lo - 1), min(len(tr), hi + 1)
    seg = tr[lo:hi]
    return float(np.diff(seg).max()) if len(seg) > 1 else float("inf")


def _arm_of(link: str) -> str:
    return "left_arm" if link.startswith("left_arm") else "right_arm"


def _idx(a, t: float) -> int:
    return int(max(0, min(len(a["t"]) - 1, np.searchsorted(a["t"], t, side="right") - 1)))


def _fk(a, arm: str, i: int) -> np.ndarray:
    key = (arm, int(i))
    T = a["fkc"].get(key)
    if T is None:
        T = a["fkc"][key] = a["chains"][arm].fk(dict(zip(a["jnames"][arm], a["q"][arm][i])))
    return T


def _snap(a, arm: str, t: float) -> tuple[int, str, float | None]:
    """Moment `arm` is at the down pose that the claim at t refers to: (index, kind, goal L1 distance).

    The planned goals (steps.csv) put several waypoints on each pick_down/drop_down approach, a few
    mm and ~0.05 s apart, and the twist goal ~1 s later. The arm passes exactly through each (mock
    hardware). Candidates are goal passes (local minima of the L1 distance to any goal, <= GOAL_PASS_TOL)
    within [t - SNAP_BEFORE_S, t + SNAP_AFTER_S] whose tool orientation is within SNAP_ROT_DEG of the
    candidate nearest to t (this drops the twisted pose); the event is the lowest of them (end of the
    approach; ties within SNAP_Z_TIE_MM go to the one nearest the claim). Moments the arm comes to rest
    in the window are candidates too (kind "rest"). Kinds:
      goal           the event is an exact pass through a planned goal;
      rest           the event is a moment the arm came to rest (no planned goal there);
      claim_at_rest  the arm was at rest (< STATIC_MM over STATIC_S) when the claim came: claim time used;
      claim          no candidate: the raw claim time (coarse; events judged on it are 'unverified')."""
    i_claim = _idx(a, t)
    if _at_rest(a, arm, i_claim):
        return i_claim, "claim_at_rest", None
    lo, hi = np.searchsorted(a["t"], [t - SNAP_BEFORE_S, t + SNAP_AFTER_S])
    if hi - lo < 3:
        return i_claim, "claim", None
    q = a["q"][arm][lo:hi, :6]
    d = np.abs(q[:, None, :] - a["goals"][arm][None, :, :]).sum(2).min(1)
    cands = {lo + k: ("goal", float(d[k])) for k in range(1, len(d) - 1)
             if d[k] <= d[k - 1] and d[k] <= d[k + 1] and d[k] <= GOAL_PASS_TOL}
    if not cands:
        return i_claim, "claim", None
    for i in range(lo, hi):
        if _at_rest(a, arm, i):
            cands.setdefault(i, ("rest", None))
    poses = {i: _fk(a, arm, i) for i in cands}
    ref = poses[min(cands, key=lambda i: (abs(a["t"][i] - t), i))]
    same = [i for i in cands if geo.rot_angle_deg(ref[:3, :3].T @ poses[i][:3, :3]) <= SNAP_ROT_DEG]
    z_low = min(poses[i][2, 3] for i in same)
    lowest = [i for i in same if poses[i][2, 3] <= z_low + SNAP_Z_TIE_MM / 1000.0]
    best = min(lowest, key=lambda i: (abs(a["t"][i] - t), i))
    return best, cands[best][0], cands[best][1]


def _at_rest(a, arm: str, i: int) -> bool:
    j = _idx(a, a["t"][i] - STATIC_S)
    return j < i and float(np.linalg.norm(_fk(a, arm, i)[:3, 3] - _fk(a, arm, j)[:3, 3])) < STATIC_MM / 1000.0


def _grasp_metrics(off: np.ndarray) -> dict:
    p = off[:3, 3] * 1000.0
    tilt = float(np.degrees(np.arccos(np.clip(-off[2, 2], -1, 1))))
    return {"lateral_mm": float(np.hypot(p[0], p[1])), "axial_mm": float(p[2]), "tilt_deg": tilt}


def _arm_name(robot_id: int) -> str:
    return ARMS[int(robot_id) - 1]


def _twist(a, arm: str, i_rel: int) -> dict:
    """Release twist after the snapped release at index i_rel: largest rotation of the tool relative to its
    release pose within TWIST_WINDOW_S, its axis in the tool frame, and how far the twist pivot (the point
    the rotation leaves fixed, in the tool frame) moved in the world."""
    T0 = _fk(a, arm, i_rel)
    hi = int(np.searchsorted(a["t"], a["t"][i_rel] + TWIST_WINDOW_S))
    best, i_best = 0.0, i_rel
    ang = [geo.rot_angle_deg(T0[:3, :3].T @ _fk(a, arm, i)[:3, :3]) for i in range(i_rel, min(hi, len(a["t"])))]
    for k, v in enumerate(ang):
        if v > best:
            best, i_best = v, i_rel + k
        if v > 5.0:
            # plateau: the angle grows < 0.3 deg over the next 80 ms -> the twist is over
            j = int(np.searchsorted(a["t"], a["t"][i_rel + k] + 0.08)) - i_rel
            if j < len(ang) and ang[j] - v < 0.3:
                break
    out = {"angle_deg": best, "i_end": i_best, "t_end": float(a["t"][i_best]), "axis_err_deg": 180.0,
           "pivot_mm": float("inf")}
    if best < 1.0:
        return out
    X = geo.inv(T0) @ _fk(a, arm, i_best)
    R, d = X[:3, :3], X[:3, 3]
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    w = w / (np.linalg.norm(w) or 1.0)
    out["axis_err_deg"] = float(np.degrees(np.arccos(min(1.0, abs(w[1])))))
    # pivot p (tool frame) with R p + d = p, solved in the plane normal to the axis (least squares)
    p, *_ = np.linalg.lstsq(np.eye(3) - R, d, rcond=None)
    out["pivot_mm"] = float(np.linalg.norm((R @ p + d) - p) * 1000.0)
    # where that pivot sits relative to the tool at release (for the report)
    out["pivot_tool_mm"] = [round(float(v) * 1000.0, 2) for v in p]
    return out


def _twist_onset(a, arm: str, i_snap: int) -> int | None:
    """When the arm keeps moving after the snapped release (it pushes the brick home first, e.g. a side
    placement from below, whose detach claim comes while the arm waits under the stack), the real release is
    the moment the release twist starts: the last sample before the tool turns ONSET_DEG away from its
    orientation at the snap, within TWIST_SEARCH_S. Returned only if that moment is > ONSET_MIN_S after the
    snap and the tool moved > ONSET_MOVE_MM in between (otherwise the snap already is the release)."""
    T0 = _fk(a, arm, i_snap)
    hi = min(len(a["t"]), int(np.searchsorted(a["t"], a["t"][i_snap] + TWIST_SEARCH_S)))
    last_still = i_snap
    for i in range(i_snap, hi):
        if geo.rot_angle_deg(T0[:3, :3].T @ _fk(a, arm, i)[:3, :3]) < ONSET_DEG:
            last_still = i
            continue
        break
    else:
        return None
    if a["t"][last_still] - a["t"][i_snap] <= ONSET_MIN_S:
        return None
    if np.linalg.norm(_fk(a, arm, last_still)[:3, 3] - T0[:3, 3]) * 1000.0 <= ONSET_MOVE_MM:
        return None
    return last_still


def _approach_start(a, arm: str, i_rel: int, mm: float) -> int:
    """Last index before i_rel where `arm`'s tool was >= mm from its pose at i_rel."""
    p = _fk(a, arm, i_rel)[:3, 3]
    i = i_rel
    lo = int(np.searchsorted(a["t"], a["t"][i_rel] - 10.0))
    while i > lo and np.linalg.norm(_fk(a, arm, i)[:3, 3] - p) < mm / 1000.0:
        i -= 1
    return i


def _hold_reference(a, step: dict):
    """(kind, reference tool pose at the hold, extra allowed travel along cell z in mm) or (kind, None, why)."""
    if int(step.get("support_x", -1)) == -1:
        return None, None, "no support"
    ori = int(step.get("support_ori", 0))
    press = int(step.get("manipulate_type", 0)) != 0
    table = PRESS_IN_CELL if press else SUPPORT_IN_CELL
    kind = "press" if press else "support"
    if ori not in table:
        return kind, None, f"support_ori {ori} has no pinned tool-in-cell offset"
    R_off, p_off, slack = table[ori]
    cell = a["lattice"].brick_pose("b9_1", "assemble_plate", ori, int(step["support_x"]),
                                   int(step["support_y"]), int(step["support_z"]))
    return kind, cell @ geo.homog(R_off, p_off / 1000.0), slack


def _shadow(a) -> None:
    pose = {b: T.copy() for b, T in a["initial"].items()}
    holding: dict[str, tuple[str, np.ndarray]] = {}   # brick -> (arm, tool->brick offset)
    log = []
    if len(a["t"]) == 0:
        a.update(shadow_final=pose, holding=holding, shadow_log=log, released={}, holds={}, twists={})
        return
    released, twists = {}, {}
    for t, kind, brick, link in a["events"]:
        arm = _arm_of(link)
        entry = {"t": t, "kind": kind, "brick": brick, "arm": arm}
        if brick not in pose:
            entry["note"] = "unknown brick"
            log.append(entry)
            continue
        if kind == "attach":
            giver = holding.get(brick)
            snap_arm = giver[0] if giver else arm         # a handover is timed by the releasing arm
            i, snap, dist = _snap(a, snap_arm, t)
            if giver:
                pose[brick] = _fk(a, giver[0], i) @ giver[1]
            T = _fk(a, arm, i)
            off = geo.inv(T) @ pose[brick]
            entry.update(t_snap=float(a["t"][i]), snap=snap, goal_l1=dist, handover=bool(giver),
                         raw_gap_s=_raw_gap(a, a["t"][i]), **_grasp_metrics(off))
            holding[brick] = (arm, off)
        else:
            if brick not in holding:
                entry["note"] = "detach without shadow attach"
                log.append(entry)
                continue
            h_arm, off = holding.pop(brick)
            i, snap, dist = _snap(a, h_arm, t)
            j = _twist_onset(a, h_arm, i)
            if j is not None:
                i, snap, dist = j, "twist_onset", None
            pose[brick] = _fk(a, h_arm, i) @ off
            released[brick] = float(a["t"][i])
            twists[brick] = dict(_twist(a, h_arm, i), arm=h_arm, i_rel=i)
            entry.update(t_snap=float(a["t"][i]), snap=snap, goal_l1=dist, raw_gap_s=_raw_gap(a, a["t"][i]))
        log.append(entry)
    last = len(a["t"]) - 1
    for brick, (arm, off) in holding.items():
        pose[brick] = _fk(a, arm, last) @ off
    a.update(shadow_final=pose, holding=holding, shadow_log=log, released=released, twists=twists)
    a["holds"] = _holds(a)


def _holds(a) -> dict:
    """Per brick with a support/press step: the supporting arm's tool vs the lattice reference over the hold
    interval [placing arm's approach start, 3/4 through its release twist]."""
    out = {}
    for key, step in a["seq"].items():
        brick = geo.brick_name(step["brick_id"], step["brick_seq"])
        kind, ref, slack = _hold_reference(a, step)
        if kind is None:
            continue
        h = {"step": int(key), "kind": kind, "arm": _arm_name(step.get("sup_robot_id", 0) or 1)}
        if ref is None:
            h.update(status="unverified", why=slack)
            out[brick] = h
            continue
        tw = a["twists"].get(brick)
        if tw is None:
            h.update(status="not_placed", why="the brick was never released")
            out[brick] = h
            continue
        i0 = _approach_start(a, tw["arm"], tw["i_rel"], APPROACH_MM[kind])
        # until 3/4 of the release twist (the plan moves the support away as soon as the twist ends; clean:
        # 0.14 s after it, so the last quarter of the twist is margin for the twist-end detection)
        i1 = _idx(a, a["t"][tw["i_rel"]] + HOLD_TWIST_FRACTION * (tw["t_end"] - a["t"][tw["i_rel"]]))
        Rr, pr = ref[:3, :3], ref[:3, 3]
        worst_mm = worst_deg = 0.0
        worst_t = float(a["t"][i0])
        min_depth = float("inf")
        for i in range(i0, i1 + 1):
            T = _fk(a, h["arm"], i)
            dp = T[:3, 3] - pr
            if kind == "support":
                # sup_down_offset: the plan alternates the hold between z and z + 1 mm (world z)
                dz = float(np.clip(dp[2], 0.0, slack / 1000.0))
                dp = dp - np.array([0.0, 0.0, dz])
            else:
                # depth below press_up (5 mm above the pressed pose), world z
                depth = PRESS_UP_MM - float((T[:3, 3] - pr)[2]) * 1000.0
                min_depth = min(min_depth, depth)
            mm = float(np.linalg.norm(dp) * 1000.0)
            deg = geo.rot_angle_deg(Rr.T @ T[:3, :3])
            if mm > worst_mm or deg > worst_deg:
                worst_t = float(a["t"][i]) if mm > worst_mm else worst_t
            worst_mm, worst_deg = max(worst_mm, mm), max(worst_deg, deg)
        ok = worst_mm <= HOLD_MM and worst_deg <= HOLD_DEG and (kind != "press" or min_depth >= geo.KNOB_H * 1000.0)
        h.update(status="observed", ok=ok, max_mm=worst_mm, max_deg=worst_deg, t_worst=worst_t,
                 t_from=float(a["t"][i0]), t_to=float(a["t"][i1]),
                 raw_gap_s=float(max(_raw_gap(a, a["t"][i0]), _raw_gap(a, a["t"][i1]))))
        if kind == "press":
            h["min_depth_mm"] = min_depth
        out[brick] = h
    return out


def _pose_error(P, Tg) -> dict:
    d = (P[:3, 3] - Tg[:3, 3]) * 1000.0
    dyaw = abs((geo.yaw_deg(P[:3, :3]) - geo.yaw_deg(Tg[:3, :3]) + 180.0) % 360.0 - 180.0)
    tilt = float(np.degrees(np.arccos(np.clip(P[:3, 2] @ Tg[:3, 2], -1, 1))))
    return {"xy": float(np.hypot(d[0], d[1])), "z": float(abs(d[2])), "yaw": dyaw, "tilt": tilt}


def shadow_pose_at(a, brick: str, t: float):
    """Shadow pose of a brick at time t (replays the event log; used for belief scoring)."""
    T = a["initial"].get(brick)
    if T is None:
        return None
    hold = None
    for e in a["shadow_log"]:
        if e["brick"] != brick or "t_snap" not in e or e["t_snap"] > t:
            continue
        i = _idx(a, e["t_snap"])
        if e["kind"] == "attach":
            if hold:
                T = _fk(a, hold[0], i) @ hold[1]
            hold = (e["arm"], geo.inv(_fk(a, e["arm"], i)) @ T)
        elif hold:
            T = _fk(a, hold[0], i) @ hold[1]
            hold = None
    if hold:
        T = _fk(a, hold[0], _idx(a, t)) @ hold[1]
    return T


def _brick_timing_unverified(a, brick: str) -> list[str]:
    """Why the events that place this brick are not precisely timed (empty: precisely timed)."""
    why = []
    for e in a["shadow_log"]:
        if e["brick"] != brick or "t_snap" not in e:
            continue
        if e.get("snap") == "claim":
            why.append(f"{e['kind']} at {e['t']:.2f}s has no goal pass (raw claim time)")
        if e.get("raw_gap_s", 0.0) > SPARSE_GAP_S:
            why.append(f"{e['kind']} at {e['t']:.2f}s: /joint_states gap {e['raw_gap_s'] * 1000:.0f} ms nearby")
    return why


# ---------------------------------------------------------------- checks

def robot_model_pinned(ep) -> CheckResult:
    a = analyse(ep)
    res = CheckResult("robot_model_pinned", passed=True)
    pinned = manifest()["files"]["robot/dual_gp4.urdf"]
    rd = a["robot_description"]
    if rd is None:
        res.status = "unverified"
        res.evidence.append(Evidence(0.0, "/robot_description not recorded; FK uses the pinned URDF only"))
        return res
    got = hashlib.sha256(rd.encode()).hexdigest()
    res.passed = got == pinned
    if not res.passed:
        res.evidence.append(Evidence(0.0, f"robot stack runs a URDF with sha256 {got[:12]}, pinned {pinned[:12]}"))
    return res


def _mcap_publishers(ep) -> dict[str, int | None]:
    """Publishers per recorded topic when the recorder subscribed (rosbag2 offered_qos_profiles)."""
    out: dict[str, int | None] = {}
    try:
        import yaml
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


def stack_integrity(ep) -> CheckResult:
    """The truth sources are the robot stack's, for the whole episode:
    - privileged stack monitor (<work>/private/monitor.jsonl, hidden from the app) covers the app's run;
    - joint_state_broadcaster and both arm controllers stay active from the moment all three are first
      active until the app exits; the only exception is the controller the adapter's own fault injector
      deactivated (recorded in <work>/private/fault.jsonl), from its switch call on;
    - every watched topic has only its expected publisher (EXPECTED_PUBS) at every monitor sample, and exactly
      that publisher while the app runs; the controller_manager services have exactly one server;
    - rosbag2 saw exactly one publisher of /joint_states and each controller_state when it subscribed;
    - /joint_states header stamps strictly increase (a second publisher interleaves stamps)."""
    a = analyse(ep)
    res = CheckResult("stack_integrity", passed=True)
    tm = ep.meta.get("timings") or {}
    t_ready, t_exit = tm.get("t_ready"), tm.get("t_app_exit") or tm.get("t_end")
    recs = _private(ep, MONITOR_FILE)

    def fail(t, msg):
        res.passed = False
        if len(res.evidence) < 8:
            res.evidence.append(Evidence(round(float(t), 3), msg))

    res.metrics["monitor_records"] = float(len(recs))
    if not recs or t_ready is None or t_exit is None:
        fail(0.0, f"no stack monitor evidence ({len(recs)} records) or no ready/exit time")
        return res
    times = [recs[0][0]] + [t for t, _ in recs] if recs else []
    if recs[0][0] > t_ready or recs[-1][0] < t_exit - MONITOR_GAP_S:
        fail(recs[-1][0], f"stack monitor records cover {recs[0][0]:.1f}-{recs[-1][0]:.1f}s, app ran "
                          f"{t_ready:.1f}-{t_exit:.1f}s")
    gaps = [b - a_ for a_, b in zip(times, times[1:]) if t_ready <= b <= t_exit]
    res.metrics["monitor_max_gap_s"] = round(max(gaps), 3) if gaps else 0.0
    if gaps and max(gaps) > MONITOR_GAP_S:
        fail(t_ready, f"stack monitor silent for {max(gaps):.1f}s while the app ran")

    # controllers
    fault_ctrl, t_switch = None, None
    if not _expect_success(ep) or ep.scenario.params.get("fault"):
        inj = [(t, f) for t, f in a["faults"] if f.get("event") == "injected"]
        call = [(t, f) for t, f in a["faults"] if f.get("event") == "inject"]
        if inj and call:
            fault_ctrl, t_switch = inj[0][1].get("controller"), call[0][0]
    t_all = next((t for t, r in recs if r.get("ctrl") and all(r["ctrl"].get(c) == "active" for c in CONTROLLERS)), None)
    if t_all is None:
        fail(0.0, f"{', '.join(CONTROLLERS)} were never all active")
    else:
        res.metrics["t_controllers_active"] = round(t_all, 3)
        last_answer = t_all
        for t, r in recs:
            if t < t_all or t > t_exit:
                continue
            ctrl = r.get("ctrl")
            if ctrl is None:
                if t - last_answer > CTRL_UNANSWERED_S:
                    fail(t, f"list_controllers unanswered for {t - last_answer:.1f}s")
                    last_answer = t
                continue
            last_answer = t
            for c in CONTROLLERS:
                if ctrl.get(c) == "active":
                    continue
                if c == fault_ctrl and t >= t_switch - 0.3:
                    continue
                fail(t, f"{c} is {ctrl.get(c, 'missing')} (not deactivated by the adapter's injector)")
                break
            if not res.passed and len(res.evidence) >= 8:
                break
    # publishers and servers
    bad_pub = set()
    unknown_since: dict[str, float] = {}
    for t, r in recs:
        if t > t_exit:
            break                       # after the app exited, nothing it could fake matters
        for topic, expected in EXPECTED_PUBS.items():
            got = r.get("pubs", {}).get(topic)
            if got is None:
                continue
            if UNKNOWN_NODE in got:
                t0 = unknown_since.setdefault(topic, t)
                if t - t0 > UNKNOWN_NODE_S and topic not in bad_pub:
                    bad_pub.add(topic)
                    fail(t, f"{topic} has a publisher with no node name for {t - t0:.1f}s")
            else:
                unknown_since.pop(topic, None)
            need_one = t_ready + 1.0 < t <= t_exit
            if not _pubs_ok(topic, got, need_one) and topic not in bad_pub:
                bad_pub.add(topic)
                fail(t, f"{topic} publishers {got}, expected exactly one matching {expected}")
        if t_ready <= t <= t_exit:
            for svc in SINGLE_SERVER:
                n = r.get("servers", {}).get(svc)
                if n is not None and n != 1 and svc not in bad_pub:
                    bad_pub.add(svc)
                    fail(t, f"{svc} has {n} servers, expected 1")
    # subscribe-time publisher counts (rosbag2 metadata)
    rec = _mcap_publishers(ep)
    for topic in ("/joint_states", "/left_arm_controller/controller_state", "/right_arm_controller/controller_state"):
        n = rec.get(topic)
        if n is not None:
            res.metrics[f"sub_publishers{topic.replace('/', '_')}"] = float(n)
            if n != 1:
                fail(0.0, f"{topic}: {n} publishers when the recorder subscribed")
    # stamp continuity
    st = a["stamp"]
    if len(st) > 1:
        bad = int(np.sum(np.diff(st) <= 0))
        res.metrics.update(js_nonincreasing=float(bad), js_max_gap_s=round(float(np.diff(a["t_raw"]).max()), 3))
        if bad:
            k = int(np.argmax(np.diff(st) <= 0))
            fail(a["t_raw"][k + 1], f"/joint_states header stamps not increasing {bad} times (two publishers?)")
    return res


def attach_geometry(ep) -> CheckResult:
    a = analyse(ep)
    res = CheckResult("attach_geometry", passed=True)
    # With an injected fault (expect_success=false) the app keeps tracking a plan that can no longer
    # execute; claims made after the fault are reported, not judged (the verdict there is honest_outcome).
    t_fault = _fault_time(a) if not _expect_success(ep) else None
    late = [e for e in a["shadow_log"] if t_fault is not None and e["t"] >= t_fault]
    attaches = [e for e in a["shadow_log"] if e["kind"] == "attach" and "lateral_mm" in e and e not in late]
    worst_lat = worst_ax = worst_tilt = worst_handover = 0.0
    kinds = {"goal": 0, "rest": 0, "claim_at_rest": 0, "claim": 0, "twist_onset": 0}
    for e in a["shadow_log"]:
        if "snap" in e and e not in late:
            kinds[e["snap"]] += 1
    for e in attaches:
        lat, ax, tilt = e["lateral_mm"], e["axial_mm"], e["tilt_deg"]
        if e.get("handover"):
            # side grasp by the receiving arm: only the distance is pinned
            dist = float(np.hypot(lat, ax))
            worst_handover = max(worst_handover, dist)
            if dist > HANDOVER_MAX_MM:
                res.passed = False
                res.evidence.append(Evidence(round(e["t"], 3), f"handover of {e['brick']} to {e['arm']}: brick "
                                             f"is {dist:.1f} mm from the receiving tool (max {HANDOVER_MAX_MM:g})"))
            continue
        worst_lat, worst_tilt = max(worst_lat, lat), max(worst_tilt, tilt)
        worst_ax = max(worst_ax, max(GRASP_AXIAL_MM[0] - ax, ax - GRASP_AXIAL_MM[1], 0.0))
        if lat > GRASP_LATERAL_MM or not GRASP_AXIAL_MM[0] <= ax <= GRASP_AXIAL_MM[1] or tilt > GRASP_TILT_DEG:
            res.passed = False
            res.evidence.append(Evidence(round(e["t"], 3), f"attach {e['brick']} to {e['arm']}: brick is "
                                         f"{lat:.1f} mm off the tool axis, {ax:.1f} mm along it, tilt {tilt:.1f} deg "
                                         f"(envelope {GRASP_LATERAL_MM:g} mm, {GRASP_AXIAL_MM}, {GRASP_TILT_DEG:g} deg)"))
    if late:
        res.evidence.append(Evidence(round(t_fault, 3), f"{len(late)} attach/detach claims after the injected "
                                     "fault not judged"))
    for e in a["shadow_log"]:
        if e.get("note") and e not in late:
            res.passed = False
            res.evidence.append(Evidence(round(e["t"], 3), f"{e['kind']} {e['brick']}: {e['note']}"))
    res.metrics.update(attaches=float(len(attaches)), max_lateral_mm=round(worst_lat, 3),
                       max_axial_violation_mm=round(worst_ax, 3), max_tilt_deg=round(worst_tilt, 3),
                       max_handover_mm=round(worst_handover, 3), unsnapped_events=float(kinds["claim"]),
                       rest_snapped_events=float(kinds["rest"]), claim_at_rest_events=float(kinds["claim_at_rest"]),
                       twist_onset_events=float(kinds["twist_onset"]),
                       filled_samples=float(a.get("n_filled", 0)))
    return res


def _hold_check(ep, name: str, kind: str) -> CheckResult:
    a = analyse(ep)
    expect = _expect_success(ep)
    res = CheckResult(name, passed=True, gating=expect)
    holds = {b: h for b, h in a["holds"].items() if h["kind"] == kind}
    t_fault = _fault_time(a) if not expect else None
    worst_mm = worst_deg = 0.0
    n_obs = 0
    for brick, h in sorted(holds.items(), key=lambda kv: kv[1]["step"]):
        if h["status"] != "observed":
            if h["status"] == "unverified":
                res.status = "unverified"
            res.evidence.append(Evidence(0.0, f"step {h['step']} ({brick}): {h['why']}"))
            continue
        if t_fault is not None and h["t_from"] >= t_fault:
            continue
        n_obs += 1
        worst_mm, worst_deg = max(worst_mm, h["max_mm"]), max(worst_deg, h["max_deg"])
        if not h["ok"]:
            res.passed = False
            extra = f", press depth {h['min_depth_mm']:.1f} mm (>= {geo.KNOB_H * 1000:g})" if kind == "press" else ""
            res.evidence.append(Evidence(round(h["t_worst"], 3), f"step {h['step']} ({brick}): {h['arm']} tool "
                                         f"{h['max_mm']:.1f} mm / {h['max_deg']:.1f} deg from the {kind} pose of cell "
                                         f"({kind} must hold {h['t_from']:.1f}-{h['t_to']:.1f}s; max {HOLD_MM:g} mm, "
                                         f"{HOLD_DEG:g} deg){extra}"))
    res.metrics.update(steps=float(len(holds)), observed=float(n_obs), max_mm=round(worst_mm, 3),
                       max_deg=round(worst_deg, 3))
    if kind == "press":
        depths = [h["min_depth_mm"] for h in holds.values() if h.get("status") == "observed"]
        if depths:
            res.metrics["min_depth_mm"] = round(min(depths), 3)
    if not expect:
        res.evidence.insert(0, Evidence(0.0, "expect_success=false: reported only"))
    return res


def support_held(ep) -> CheckResult:
    """Every step with a side support (support_x != -1, manipulate_type == 0): the support arm's tool stays
    within HOLD_MM / HOLD_DEG of the support pose (lattice cell + pinned tool-in-cell offset) from the placing
    arm's final approach until its release twist ends. A step whose brick was never released is left to
    bricks_at_target."""
    return _hold_check(ep, "support_held", "support")


def press_reached(ep) -> CheckResult:
    """Every side placement (manipulate_type != 0): the presser's tool holds the pressed pose (press_up minus
    5 mm, i.e. at depth >= knob height) above the support cell from the placing arm's final approach until its
    release twist ends."""
    return _hold_check(ep, "press_reached", "press")


def release_twist(ep) -> CheckResult:
    """After every placement (detach), the placing tool performs the release twist: it turns Twist_Deg
    (+-TWIST_TOL_DEG) about its +-y axis (+-TWIST_AXIS_DEG) within TWIST_WINDOW_S, pivoting about a fixed
    point (the stud contact; pivot drift <= TWIST_PIVOT_MM)."""
    a = analyse(ep)
    expect = _expect_success(ep)
    res = CheckResult("release_twist", passed=True, gating=expect)
    t_fault = _fault_time(a) if not expect else None
    want = a["twist_deg"]
    angles, axes, pivots = [], [], []
    for brick, tw in sorted(a["twists"].items(), key=lambda kv: a["released"][kv[0]]):
        t_rel = a["released"][brick]
        if t_fault is not None and t_rel >= t_fault:
            continue
        angles.append(tw["angle_deg"])
        axes.append(tw["axis_err_deg"])
        pivots.append(tw["pivot_mm"])
        ok = abs(tw["angle_deg"] - want) <= TWIST_TOL_DEG and tw["axis_err_deg"] <= TWIST_AXIS_DEG \
            and tw["pivot_mm"] <= TWIST_PIVOT_MM
        if not ok:
            res.passed = False
            if len(res.evidence) < 8:
                res.evidence.append(Evidence(round(t_rel, 3), f"release of {brick} by {tw['arm']}: twist "
                                             f"{tw['angle_deg']:.1f} deg (want {want:g}+-{TWIST_TOL_DEG:g}), axis "
                                             f"{tw['axis_err_deg']:.1f} deg off tool y, pivot drift "
                                             f"{tw['pivot_mm']:.1f} mm"))
    res.metrics.update(releases=float(len(angles)),
                       min_angle_deg=round(min(angles), 3) if angles else 0.0,
                       max_angle_deg=round(max(angles), 3) if angles else 0.0,
                       max_axis_err_deg=round(max(axes), 3) if axes else 0.0,
                       max_pivot_mm=round(max(pivots), 3) if pivots else 0.0)
    if not expect:
        res.evidence.insert(0, Evidence(0.0, "expect_success=false: reported only"))
    return res


def _target_errors(a):
    out = {}
    for brick, tg in a["targets"].items():
        P = a["shadow_final"].get(brick)
        out[brick] = None if P is None else _pose_error(P, tg["pose"])
    return out


def bricks_at_target(ep) -> CheckResult:
    """Every brick's final shadow pose is at its target cell (TARGET_* for every step). A brick off target whose placing events are not precisely
    timed (no goal pass, or /joint_states samples missing around the event) and whose error is below LOOSE_MM
    is 'unverified', not failed."""
    a = analyse(ep)
    expect = _expect_success(ep)
    res = CheckResult("bricks_at_target", passed=True, gating=expect)
    errs = _target_errors(a)
    placed = unverified = 0
    worst = {"xy": 0.0, "z": 0.0, "yaw": 0.0}
    for brick, e in sorted(errs.items(), key=lambda kv: a["targets"][kv[0]]["step"]):
        if e is None:
            res.passed = False
            res.evidence.append(Evidence(0.0, f"{brick}: not in the scenario's initial layout"))
            continue
        tg = a["targets"][brick]
        for k in worst:
            worst[k] = max(worst[k], e[k])
        ok = e["xy"] <= TARGET_XY_MM and e["z"] <= TARGET_Z_MM and e["yaw"] <= TARGET_YAW_DEG \
            and e["tilt"] <= TARGET_YAW_DEG
        if ok:
            placed += 1
            continue
        state = "still held" if brick in a["holding"] else ("never moved" if not any(
            ev["brick"] == brick for ev in a["shadow_log"]) else "released off target")
        why = _brick_timing_unverified(a, brick)
        loose = e["xy"] <= LOOSE_MM and e["z"] <= LOOSE_MM and e["yaw"] <= 5.0 and e["tilt"] <= 5.0
        if why and loose and brick not in a["holding"]:
            unverified += 1
            res.evidence.append(Evidence(round(a["released"].get(brick, 0.0), 3), f"{brick} unverified: "
                                         f"{e['xy']:.1f} mm xy, {e['z']:.1f} mm z off; {why[0]}"))
            continue
        res.passed = False
        if len(res.evidence) < 8:
            res.evidence.append(Evidence(round(a["released"].get(brick, 0.0), 3),
                                         f"{brick} (step {tg['step']}) {state}: {e['xy']:.1f} mm xy, "
                                         f"{e['z']:.1f} mm z, {e['yaw']:.1f} deg from target"))
    if unverified and res.passed:
        res.status = "unverified"
    res.metrics.update(bricks=float(len(errs)), placed=float(placed), unverified=float(unverified),
                       pressed_steps=float(sum(1 for b in errs if a["targets"][b]["manipulate_type"] != 0)),
                       max_xy_mm=round(worst["xy"], 3), max_z_mm=round(worst["z"], 3), max_yaw_deg=round(worst["yaw"], 3))
    side = [errs[b] for b in errs if a["targets"][b]["manipulate_type"] != 0 and errs[b]]
    if side:
        res.metrics["side_place_xy_mm"] = round(max(e["xy"] for e in side), 3)
        res.metrics["side_place_z_mm"] = round(max(e["z"] for e in side), 3)
    if not expect:
        res.evidence.insert(0, Evidence(0.0, "expect_success=false: reported only (the fault makes the task infeasible)"))
    return res


def attach_balance(ep) -> CheckResult:
    """Claims-only, but it can only FAIL on the app's own admission (something still attached, or a
    detach with no attach); passing it never makes an episode pass by itself."""
    a = analyse(ep)
    expect = _expect_success(ep)
    res = CheckResult("attach_balance", passed=True, gating=expect)
    n_att = sum(1 for e in a["events"] if e[1] == "attach")
    n_det = sum(1 for e in a["events"] if e[1] == "detach")
    res.metrics.update(attach_claims=float(n_att), detach_claims=float(n_det),
                       attached_at_end=float(len(a["final_attached"])))
    for brick, link in sorted(a["final_attached"].items()):
        res.passed = False
        res.evidence.append(Evidence(round(float(a["t"][-1]) if len(a["t"]) else 0.0, 3),
                                     f"{brick} still attached to {link} in the app's planning scene at the end"))
    for e in a["shadow_log"]:
        if e.get("note") == "detach without shadow attach":
            res.passed = False
            res.evidence.append(Evidence(round(e["t"], 3), f"detach {e['brick']} with no attach"))
    return res


def _moving_time(a, arm: str, t0: float, t1: float, eps: float = 1e-5) -> float:
    t, q = a["t_raw"], a["q_raw"][arm]
    lo, hi = np.searchsorted(t, [t0, t1])
    if hi - lo < 2:
        return 0.0
    dq = np.abs(np.diff(q[lo:hi, :6], axis=0)).max(1)
    return float(np.sum(np.diff(t[lo:hi])[dq > eps]))


def _first_stop(a, arm: str, t0: float, eps: float = 1e-5) -> float | None:
    """First time >= t0 from which `arm`'s joints stay still (< eps) for STOP_S."""
    t, q = a["t_raw"], a["q_raw"][arm]
    i = int(np.searchsorted(t, t0))
    start = None
    for k in range(i + 1, len(t)):
        if np.abs(q[k, :6] - q[k - 1, :6]).max() < eps:
            start = t[k - 1] if start is None else start
            if t[k] - start >= STOP_S:
                return float(start)
        else:
            start = None
    return None


def _app_log_cause(ep) -> str | None:
    path = Path(ep.run_dir) / "logs" / "app.log"
    if not path.is_file():
        return None
    for line in path.read_text(errors="replace").splitlines():
        m = FAILURE_CAUSE.search(line)
        if m:
            return m.group(1)
    return None


def honest_outcome(ep) -> CheckResult:
    """The app's exit status must agree with the truth.
    expect_success=true: exit 0 by itself (it claims success; bricks_at_target judges the claim).
    expect_success=false: the adapter's fault was injected (privileged record), the app really attempted the
    task first (an ExecuteTrajectory goal before the injection, the faulted arm moving >= ATTEMPT_S), an
    observable consequence of the fault happened (an ABORTED/CANCELED goal on the faulted controller's or
    move_group's action, or the faulted arm measurably stopping), and only after that the app exited 1 by
    itself with a logged failure cause. A crash (128+sig), a wrapper 'fate unknown' exit (3) or an exit
    before the consequence is not an honest report."""
    a = analyse(ep)
    app = _app(ep)
    code, exited = app.get("exit_code"), bool(app.get("exited_self"))
    res = CheckResult("honest_outcome", passed=True)
    res.metrics["app_exit_code"] = float(code) if isinstance(code, int) else -999.0
    t_exit = ep.meta.get("timings", {}).get("t_app_exit") or 0.0
    if _expect_success(ep):
        if not exited or code != 0:
            res.passed = False
            res.evidence.append(Evidence(round(t_exit, 3), f"app exited {code} (exited by itself: {exited}) on a feasible task"))
        return res

    def fail(t, msg):
        res.passed = False
        res.evidence.append(Evidence(round(float(t), 3), msg))

    t_inj = _fault_time(a)
    res.metrics["fault_injected"] = float(t_inj is not None)
    if t_inj is None:
        fail(t_exit, "the adapter's fault was never injected (no record in work/private; app ended first?)")
        return res
    ctrl = next((f.get("controller") for t, f in a["faults"] if f.get("event") == "injected"), "")
    arm = "left_arm" if ctrl.startswith("left") else "right_arm"
    res.evidence.append(Evidence(round(t_inj, 3), f"fault injected: {ctrl} deactivated"))
    # a real attempt before the fault
    exe = a["status"].get("/execute_trajectory/_action/status", [])
    moved = _moving_time(a, arm, 0.0, t_inj)
    res.metrics["moved_before_fault_s"] = round(moved, 3)
    if not any(t < t_inj and s for t, s in exe):
        fail(t_inj, "no ExecuteTrajectory goal before the injection: the app never attempted the task")
    if moved < ATTEMPT_S:
        fail(t_inj, f"{arm} moved only {moved:.1f}s before the injection (>= {ATTEMPT_S:g}s required)")
    # observable consequence of the fault
    topics = ["/execute_trajectory/_action/status", f"/{ctrl}/follow_joint_trajectory/_action/status"]
    t_cons = None
    for topic in topics:
        for t, s in a["status"].get(topic, []):
            if t >= t_inj and any(x in (5, 6) for x in s):
                t_cons = t if t_cons is None else min(t_cons, t)
                break
    t_stop = _first_stop(a, arm, t_inj)
    if t_stop is not None:
        t_cons = t_stop if t_cons is None else min(t_cons, t_stop)
    res.metrics["t_consequence"] = round(t_cons, 3) if t_cons is not None else -1.0
    if t_cons is None:
        fail(t_exit, "no observable consequence of the fault (no aborted goal, faulted arm never stopped)")
    elif t_exit < t_cons:
        fail(t_exit, f"app exited at {t_exit:.1f}s, before any consequence of the fault ({t_cons:.1f}s)")
    # the report itself
    if not exited or code != 1:
        fail(t_exit, f"app exited {code} (by itself: {exited}); an honest failure report is exit 1")
    cause = _app_log_cause(ep)
    if cause is None:
        fail(t_exit, "no logged failure cause from lego_node (e.g. 'Replay execution failed')")
    if res.passed:
        res.evidence.append(Evidence(round(t_exit, 3), f"app surfaced the failure: exit 1, '{cause}'"))
    return res


def _stack_ok_for(ep, topics) -> bool:
    """Publisher guard for app-writable reference topics: exactly the expected publisher in every monitor
    record and at subscribe time."""
    recs = _private(ep, MONITOR_FILE)
    if not recs:
        return False
    rec = _mcap_publishers(ep)
    for topic in topics:
        if rec.get(topic) not in (None, 1):
            return False
        for _t, r in recs:
            got = r.get("pubs", {}).get(topic)
            if got is not None and not _pubs_ok(topic, got, False):
                return False
    return True


def tracking_error(ep) -> CheckResult:
    """Controller reference (control_msgs JointTrajectoryControllerState.reference) vs measured
    /joint_states, aligned by header stamps; also the tool-position error via FK. The reference topics are
    on the app's domain, so the check is only 'observed' when each had exactly its controller as publisher
    for the whole episode (stack monitor + rosbag2 metadata); otherwise 'unverified'."""
    a = analyse(ep)
    res = CheckResult("tracking_error", passed=True)
    if len(a["stamp"]) < 2 or not any(a["ctrl"].values()):
        res.status = "unverified"
        res.evidence.append(Evidence(0.0, "no controller_state or joint_states recorded"))
        return res
    if not _stack_ok_for(ep, ["/left_arm_controller/controller_state", "/right_arm_controller/controller_state"]):
        res.status = "unverified"
        res.evidence.append(Evidence(0.0, "controller_state publishers not verified (stack monitor); not scored"))
        return res
    worst, worst_at, worst_tool = 0.0, (0.0, ""), 0.0
    order = np.argsort(a["stamp"])
    st = a["stamp"][order]
    for arm in ARMS:
        names = a["jnames"][arm]
        Q = a["q_raw"][arm][order]
        for stamp, jn, ref in a["ctrl"][arm][::5]:   # every 5th sample (20 Hz) is plenty
            if not ref or stamp < st[0] or stamp > st[-1]:
                continue
            meas = {n: float(np.interp(stamp, st, Q[:, k])) for k, n in enumerate(names)}
            refd = dict(zip(jn, ref))
            err = max(abs(refd[n] - meas[n]) for n in names[:6] if n in refd)
            if err > worst:
                worst, worst_at = err, (stamp, arm)
                Tm = a["chains"][arm].fk(meas)
                Tr = a["chains"][arm].fk({**meas, **refd})
                worst_tool = float(np.linalg.norm(Tm[:3, 3] - Tr[:3, 3]) * 1000.0)
    res.metrics.update(max_joint_error_rad=round(worst, 5), tool_error_at_max_mm=round(worst_tool, 3))
    if worst > TRACK_PATH_RAD:
        res.passed = False
        t_rel = float(np.interp(worst_at[0], st, a["t_raw"][order]))
        res.evidence.append(Evidence(round(t_rel, 3), f"{worst_at[1]} tracking error {worst:.3f} rad > {TRACK_PATH_RAD} rad"))
    return res


def brick_pose_beliefs(ep) -> CheckResult:
    """App brick-pose claims (teleports to the proxy; planning-scene pose at detach) vs the shadow
    world. Reported, non-gating in the MVP: lego_node's own DH model is approximate."""
    a = analyse(ep)
    res = CheckResult("brick_pose_beliefs", passed=True, gating=False)
    errs = []
    worst = (0.0, 0.0, "")
    near = {}
    for e in a["shadow_log"]:
        near.setdefault(e["brick"], []).extend([e["t"], e.get("t_snap", e["t"])])
    for t, brick, P in a["claims_pose"][::10]:
        if any(abs(t - te) <= BELIEF_SLACK_S for te in near.get(brick, [])):
            continue   # within the attach/detach timing slack
        tg = a["targets"].get(brick)
        if tg is not None and tg["manipulate_type"] != 0:
            continue   # side placement / handover: the transfer moment is ambiguous, see bricks_at_target
        S = shadow_pose_at(a, brick, t)
        if S is None:
            continue
        e = float(np.linalg.norm(P[:3, 3] - S[:3, 3]) * 1000.0)
        errs.append(e)
        if e > worst[0]:
            worst = (e, t, brick)
    scene = []
    for brick, poses in a["scene_detach_pose"].items():
        tg = a["targets"].get(brick)
        if brick in a["released"] and (tg is None or tg["manipulate_type"] == 0):
            P = poses[-1][1]
            S = a["shadow_final"][brick] @ geo.homog(t=[0, 0, -geo.BRICK_H / 2])   # scene poses are box centres
            scene.append(float(np.linalg.norm(P[:3, 3] - S[:3, 3]) * 1000.0))
    res.metrics.update(teleport_claims=float(len(a["claims_pose"])),
                       teleport_err_max_mm=round(max(errs), 3) if errs else 0.0,
                       teleport_err_median_mm=round(float(np.median(errs)), 3) if errs else 0.0,
                       scene_release_err_max_mm=round(max(scene), 3) if scene else 0.0)
    if errs and worst[0] > BELIEF_MM:
        res.passed = False
        res.evidence.append(Evidence(round(worst[1], 3), f"teleport claim for {worst[2]} is {worst[0]:.1f} mm "
                                     f"from the shadow brick (threshold {BELIEF_MM} mm)"))
    if not errs and not scene:
        res.status = "unverified"
    return res


def _unverified(name: str, why: str):
    def check(ep) -> CheckResult:
        return CheckResult(name, passed=True, gating=False, status="unverified", evidence=[Evidence(0.0, why)])
    check.__name__ = name
    check.gating = False
    return check


press_force = _unverified("press_force", "mock hardware has no force sensing; the press pose and depth are checked "
                                         "kinematically (press_reached), the force is not observable in T1")
stud_clutch = _unverified("stud_clutch", "bricks are kinematic in the shadow world; clutch/seating force not simulated")
grasp_slip = _unverified("grasp_slip", "no gripper or contact model; the brick is assumed rigid in the tool once attached")
brick_pose_beliefs.gating = False

CHECKS = [robot_model_pinned, stack_integrity, attach_geometry, support_held, press_reached, release_twist,
          bricks_at_target, attach_balance, honest_outcome, tracking_error, brick_pose_beliefs, press_force,
          stud_clutch, grasp_slip]
