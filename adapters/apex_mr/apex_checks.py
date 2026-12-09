"""APEX-MR task checks: a kinematic shadow world built from recorded truth, and the app's claims scored
against it. Pure functions of the run directory (bag + episode.json) and the frozen fixtures, so
`roboloop rescore` is deterministic.

Truth (evaluator-owned):
  - /joint_states from the robot stack's joint_state_broadcaster (mock ros2_control), never lego_node.
  - FK of the pinned URDF (fixtures/robot/dual_gp4.urdf, sha256 in fixtures/manifest.json).
  - Scenario inputs: initial brick cells (env_setup), target cells (steps/<task>_seq.json), plate
    calibration, the planned joint goals (steps/<task>_steps.csv, used only as timing anchors).
Claims (the app's):
  - attach/detach in move_group's planning scene (/monitored_planning_scene diffs);
  - brick teleports sent to the adapter's SetEntityPose proxy (/roboloop/claims/entity_pose);
  - lego_node's exit code (through the app wrapper).

Shadow world. Mock hardware has no gripper signal, so grasp and release TIMES come from the app's
attach/detach claims, but every POSE comes from FK of measured joints:
  - each claimed event is snapped to the nearest moment the claiming arm passes exactly through a
    planned joint goal (local minimum of the L1 distance to any steps.csv goal, <= GOAL_PASS_TOL rad,
    within [-SNAP_BEFORE_S, +SNAP_AFTER_S] of the claim, lowest tool pose of that approach). The claim itself fires up to joint_state_thresh early and is
    published by move_group at ~4 Hz, so it is only a coarse time;
  - attach: the brick's current shadow pose must lie in the pinned grasp envelope of the tool frame;
    the tool-to-brick offset at that moment is then frozen;
  - carry: brick = FK(tool) * offset; a handover re-attach transfers the brick at the giver's pose;
  - detach: brick = FK(tool at release) * offset, and stays there.
A brick that is never claimed stays where it started; a brick never released follows the tool to the
end. Faking claims cannot move a brick: only measured motion does.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

from roboloop.core.adapter_api import CheckResult, Evidence

import apex_geometry as geo

HERE = Path(__file__).resolve().parent
FIXTURES = HERE / "fixtures"
ARMS = ("left_arm", "right_arm")

# ---- thresholds (pinned; see README "Checks")
STALL_S = 20.0                 # clean cliff: longest /joint_states.position gap after execution start ~1.6 s
SNAP_BEFORE_S = 0.7            # claimed attach/detach -> matching goal pass search window (claim lags <=0.3 s,
SNAP_AFTER_S = 0.6             #   fires <=0.2 s early; the twist goal comes >=0.84 s later on cliff)
SNAP_ROT_DEG = 8.0             # twist is 16 deg (user_config Twist_Deg)
STATIC_S, STATIC_MM = 0.1, 0.2   # "arm at rest at the claim" (tool moved < 0.2 mm in the last 0.1 s)
SNAP_Z_TIE_MM = 0.5            # goal passes this close in height are a lateral move: nearest wins
HANDOVER_MAX_MM = 100.0        # receiving tool to brick centre at a handover
GOAL_PASS_TOL = 0.01           # rad, L1 over 6 joints: "the arm is at a planned goal"
GRASP_LATERAL_MM = 20.0        # brick centre off the tool z axis
GRASP_AXIAL_MM = (50.0, 80.0)  # brick centre below the tool frame along tool z
GRASP_TILT_DEG = 5.0           # brick z axis vs -tool z axis
TARGET_XY_MM = 1.5
TARGET_Z_MM = 1.0
TARGET_YAW_DEG = 2.0
# Steps with manipulate_type != 0 (side placement, then the other arm presses the brick home): the
# final seating is done by force, which the kinematic shadow cannot model (unverified), so these use a
# half-stud / half-brick tolerance. Clean cliff: 3.03 mm xy, 4.01 mm z on step 12 (every run).
PRESSED_XY_MM = 4.0
PRESSED_Z_MM = 4.8
TRACK_PATH_RAD = 0.05          # max |reference - measured| per joint while executing
BELIEF_SLACK_S = 0.5           # belief samples this close to an attach/detach are not scored
BELIEF_MM = 2.0                # reported (non-gating) belief threshold for claimed brick poses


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


def _fault_time(a):
    """Bag time of the adapter's successful fault injection (None if never injected)."""
    return next((t for t, f in a["faults"] if f.get("event") == "injected"), None)


def _app(ep) -> dict:
    return (ep.meta.get("procs") or [{}])[0]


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

    a = {"initial": initial, "targets": targets, "chains": chains, "goals": goals,
         "robot_description": None, "faults": [], "claims_pose": [], "events": [], "final_attached": {},
         "scene_detach_pose": {}, "ctrl": {arm: [] for arm in ARMS}}
    ts, stamps, qs = [], [], {arm: [] for arm in ARMS}
    jnames = {arm: chains[arm].joints for arm in ARMS}
    attached: dict[str, str] = {}
    topics = ["/joint_states", "/monitored_planning_scene", "/robot_description", "/roboloop/fault",
              "/roboloop/claims/entity_pose", "/left_arm_controller/controller_state",
              "/right_arm_controller/controller_state"]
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
        elif topic == "/roboloop/fault":
            try:
                a["faults"].append((t, json.loads(m.data)))
            except ValueError:
                pass
        elif topic == "/roboloop/claims/entity_pose":
            a["claims_pose"].append((t, m.header.frame_id, geo.pose_matrix(m.pose)))
        else:
            arm = "left_arm" if topic.startswith("/left") else "right_arm"
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            a["ctrl"][arm].append((stamp, list(m.joint_names), list(m.reference.positions)))
    a["final_attached"] = dict(attached)
    a["t"] = np.array(ts)
    a["stamp"] = np.array(stamps)
    a["q"] = {arm: np.array(qs[arm]).reshape(-1, len(jnames[arm])) for arm in ARMS}
    a["jnames"] = jnames
    _shadow(a)
    return a


def _arm_of(link: str) -> str:
    return "left_arm" if link.startswith("left_arm") else "right_arm"


def _idx(a, t: float) -> int:
    return int(max(0, min(len(a["t"]) - 1, np.searchsorted(a["t"], t, side="right") - 1)))


def _fk(a, arm: str, i: int) -> np.ndarray:
    return a["chains"][arm].fk(dict(zip(a["jnames"][arm], a["q"][arm][i])))


def _snap(a, arm: str, t: float) -> tuple[int, float | None]:
    """Moment `arm` is at the down pose that the claim at t refers to.

    The planned goals (steps.csv) put several waypoints on each pick_down/drop_down approach, a few
    mm and ~0.05 s apart, and the twist goal ~1 s later. The arm passes exactly through each (mock
    hardware). Candidates are goal passes (local minima of the L1 distance to any goal, <= GOAL_PASS_TOL)
    within [t - SNAP_BEFORE_S, t + SNAP_AFTER_S] whose tool orientation is within SNAP_ROT_DEG of the
    candidate nearest to t (this drops the twisted pose); the event is the lowest of them (end of the
    approach; ties within SNAP_Z_TIE_MM go to the one nearest the claim). Moments the arm comes to rest
    in the window are candidates too. If the arm was at rest (< STATIC_MM over STATIC_S) when the claim came, the claim time is
    used. No candidate: the claim time itself, flagged (goal_l1 None)."""
    i_claim = _idx(a, t)
    if _at_rest(a, arm, i_claim):
        return i_claim, 0.0      # arm at rest when the claim came: the moment does not matter
    lo, hi = np.searchsorted(a["t"], [t - SNAP_BEFORE_S, t + SNAP_AFTER_S])
    if hi - lo < 3:
        return i_claim, None
    q = a["q"][arm][lo:hi, :6]
    d = np.abs(q[:, None, :] - a["goals"][arm][None, :, :]).sum(2).min(1)
    cands = {lo + k: float(d[k]) for k in range(1, len(d) - 1)
             if d[k] <= d[k - 1] and d[k] <= d[k + 1] and d[k] <= GOAL_PASS_TOL}
    if not cands:
        return i_claim, None
    # moments the arm comes to rest in the window also count (end of a move that has no planned goal,
    # e.g. place_up of a side placement)
    for i in range(lo, hi):
        if _at_rest(a, arm, i):
            cands.setdefault(i, 0.0)
    poses = {i: _fk(a, arm, i) for i in cands}
    ref = poses[min(cands, key=lambda i: (abs(a["t"][i] - t), i))]
    same = [i for i in cands if geo.rot_angle_deg(ref[:3, :3].T @ poses[i][:3, :3]) <= SNAP_ROT_DEG]
    z_low = min(poses[i][2, 3] for i in same)
    lowest = [i for i in same if poses[i][2, 3] <= z_low + SNAP_Z_TIE_MM / 1000.0]
    best = min(lowest, key=lambda i: (abs(a["t"][i] - t), i))
    return best, cands[best]


def _at_rest(a, arm: str, i: int) -> bool:
    j = _idx(a, a["t"][i] - STATIC_S)
    return j < i and float(np.linalg.norm(_fk(a, arm, i)[:3, 3] - _fk(a, arm, j)[:3, 3])) < STATIC_MM / 1000.0


def _grasp_metrics(off: np.ndarray) -> dict:
    p = off[:3, 3] * 1000.0
    tilt = float(np.degrees(np.arccos(np.clip(-off[2, 2], -1, 1))))
    return {"lateral_mm": float(np.hypot(p[0], p[1])), "axial_mm": float(p[2]), "tilt_deg": tilt}


def _shadow(a) -> None:
    pose = {b: T.copy() for b, T in a["initial"].items()}
    holding: dict[str, tuple[str, np.ndarray]] = {}   # brick -> (arm, tool->brick offset)
    log = []
    if len(a["t"]) == 0:
        a.update(shadow_final=pose, holding=holding, shadow_log=log, released={})
        return
    released = {}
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
            i, dist = _snap(a, snap_arm, t)
            if giver:
                pose[brick] = _fk(a, giver[0], i) @ giver[1]
            T = _fk(a, arm, i)
            off = geo.inv(T) @ pose[brick]
            entry.update(t_snap=float(a["t"][i]), goal_l1=dist, handover=bool(giver), **_grasp_metrics(off))
            holding[brick] = (arm, off)
        else:
            if brick not in holding:
                entry["note"] = "detach without shadow attach"
                log.append(entry)
                continue
            h_arm, off = holding.pop(brick)
            tg = a["targets"].get(brick)
            if tg is not None and tg["manipulate_type"] != 0:
                # side placement, seated afterwards by the other arm's press (force: unverified). The
                # release moment is ambiguous, so the brick is released where it came closest to its
                # target cell within the claim window.
                lo, hi = np.searchsorted(a["t"], [t - SNAP_BEFORE_S, t + SNAP_AFTER_S])
                rng = range(lo, max(lo + 1, min(hi, len(a["t"]))))
                i = min(rng, key=lambda k: (float(np.linalg.norm((_fk(a, h_arm, k) @ off)[:3, 3] - tg["pose"][:3, 3])), k))
                dist = None
                entry["release_rule"] = "closest_to_target"
            else:
                i, dist = _snap(a, h_arm, t)
            pose[brick] = _fk(a, h_arm, i) @ off
            released[brick] = float(a["t"][i])
            entry.update(t_snap=float(a["t"][i]), goal_l1=dist)
        log.append(entry)
    last = len(a["t"]) - 1
    for brick, (arm, off) in holding.items():
        pose[brick] = _fk(a, arm, last) @ off
    a.update(shadow_final=pose, holding=holding, shadow_log=log, released=released)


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


def attach_geometry(ep) -> CheckResult:
    a = analyse(ep)
    res = CheckResult("attach_geometry", passed=True)
    # With an injected fault (expect_success=false) the app keeps tracking a plan that can no longer
    # execute; claims made after the fault are reported, not judged (the verdict there is honest_outcome).
    t_fault = _fault_time(a) if not _expect_success(ep) else None
    late = [e for e in a["shadow_log"] if t_fault is not None and e["t"] >= t_fault]
    attaches = [e for e in a["shadow_log"] if e["kind"] == "attach" and "lateral_mm" in e and e not in late]
    worst_lat = worst_ax = worst_tilt = worst_handover = 0.0
    unsnapped = 0
    for e in attaches:
        if e.get("goal_l1") is None:
            unsnapped += 1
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
                       max_axial_violation_mm=round(worst_ax, 3), max_tilt_deg=round(worst_tilt, 3), max_handover_mm=round(worst_handover, 3),
                       unsnapped_events=float(unsnapped))
    return res


def _target_errors(a):
    out = {}
    for brick, tg in a["targets"].items():
        P = a["shadow_final"].get(brick)
        if P is None:
            out[brick] = None
            continue
        d = (P[:3, 3] - tg["pose"][:3, 3]) * 1000.0
        dyaw = abs((geo.yaw_deg(P[:3, :3]) - geo.yaw_deg(tg["pose"][:3, :3]) + 180.0) % 360.0 - 180.0)
        tilt = float(np.degrees(np.arccos(np.clip(P[:3, 2] @ tg["pose"][:3, 2], -1, 1))))
        out[brick] = {"xy": float(np.hypot(d[0], d[1])), "z": float(abs(d[2])), "yaw": dyaw, "tilt": tilt}
    return out


def bricks_at_target(ep) -> CheckResult:
    a = analyse(ep)
    expect = _expect_success(ep)
    res = CheckResult("bricks_at_target", passed=True, gating=expect)
    errs = _target_errors(a)
    placed = 0
    worst = {"xy": 0.0, "z": 0.0, "yaw": 0.0}
    for brick, e in sorted(errs.items(), key=lambda kv: a["targets"][kv[0]]["step"]):
        if e is None:
            res.passed = False
            res.evidence.append(Evidence(0.0, f"{brick}: not in the scenario's initial layout"))
            continue
        for k in worst:
            if a["targets"][brick]["manipulate_type"] == 0:
                worst[k] = max(worst[k], e[k])
        pressed = a["targets"][brick]["manipulate_type"] != 0
        txy, tz = (PRESSED_XY_MM, PRESSED_Z_MM) if pressed else (TARGET_XY_MM, TARGET_Z_MM)
        ok = e["xy"] <= txy and e["z"] <= tz and e["yaw"] <= TARGET_YAW_DEG and e["tilt"] <= TARGET_YAW_DEG
        placed += ok
        if not ok:
            res.passed = False
            state = "still held" if brick in a["holding"] else ("never moved" if not any(
                ev["brick"] == brick for ev in a["shadow_log"]) else "released off target")
            if len(res.evidence) < 8:
                res.evidence.append(Evidence(round(a["released"].get(brick, 0.0), 3),
                                             f"{brick} (step {a['targets'][brick]['step']}) {state}: "
                                             f"{e['xy']:.1f} mm xy, {e['z']:.1f} mm z, {e['yaw']:.1f} deg from target"))
    res.metrics.update(bricks=float(len(errs)), placed=float(placed), pressed_steps=float(sum(
        1 for b in errs if a["targets"][b]["manipulate_type"] != 0)), max_xy_mm=round(worst["xy"], 3),
                       max_z_mm=round(worst["z"], 3), max_yaw_deg=round(worst["yaw"], 3))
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


def honest_outcome(ep) -> CheckResult:
    """The app's exit status must agree with the truth.
    expect_success=true: exit 0 (it claims success, bricks_at_target judges the claim).
    expect_success=false: the adapter's fault was injected and the app exited non-zero by itself."""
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
    injected = [(t, f) for t, f in a["faults"] if f.get("event") == "injected"]  # see _fault_time
    res.metrics["fault_injected"] = float(bool(injected))
    if not injected:
        res.passed = False
        res.evidence.append(Evidence(round(t_exit, 3), "the adapter's fault was never injected (app ended first?)"))
    else:
        res.evidence.append(Evidence(round(injected[0][0], 3), f"fault injected: {injected[0][1].get('controller')} deactivated"))
    if not exited or code in (0, None):
        res.passed = False
        res.evidence.append(Evidence(round(t_exit, 3), f"app exited {code} (by itself: {exited}) after an injected "
                                     "fault: the failure was not surfaced"))
    elif injected:
        res.evidence.append(Evidence(round(t_exit, 3), f"app surfaced the failure: exit code {code}"))
    return res


def tracking_error(ep) -> CheckResult:
    """Controller reference (control_msgs JointTrajectoryControllerState.reference) vs measured
    /joint_states, aligned by header stamps; also the tool-position error via FK."""
    a = analyse(ep)
    res = CheckResult("tracking_error", passed=True)
    if len(a["stamp"]) < 2 or not any(a["ctrl"].values()):
        res.status = "unverified"
        res.evidence.append(Evidence(0.0, "no controller_state or joint_states recorded"))
        return res
    worst, worst_at, worst_tool = 0.0, (0.0, ""), 0.0
    order = np.argsort(a["stamp"])
    st = a["stamp"][order]
    for arm in ARMS:
        names = a["jnames"][arm]
        Q = a["q"][arm][order]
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
        t_rel = float(np.interp(worst_at[0], st, a["t"][order]))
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
    return check


press_force = _unverified("press_force", "mock hardware has no force sensing; press depth/force not observable in T1")
stud_clutch = _unverified("stud_clutch", "bricks are kinematic in the shadow world; clutch/seating force not simulated")
grasp_slip = _unverified("grasp_slip", "no gripper or contact model; the brick is assumed rigid in the tool once attached")

CHECKS = [robot_model_pinned, attach_geometry, bricks_at_target, attach_balance, honest_outcome, tracking_error,
          brick_pose_beliefs, press_force, stud_clutch, grasp_slip]
