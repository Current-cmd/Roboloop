"""Roboloop adapter #2: single-arm MuJoCo pick-and-place (Franka Panda via mujoco_ros2_control).

Code under test: ~/Developer/mujoco_pick_app (ROS 2 app talking only to two action servers).
World (infrastructure, frozen, privileged): ~/roboloop_ws, package roboloop_mujoco_sim. Its git HEAD is
recorded in the sim proc env (ROBOLOOP_WORLD_HEAD), so it lands in episode.json and in the workspace digest.

Trust boundary: every gating check below reads only the privileged truth topics published by the plugin
inside the simulator process (/roboloop/truth/objects, /roboloop/truth/contacts), plus runner-observed
facts (exit codes) and the recorded diff of the app repo. The app's own /app/result is only ever the thing
being judged (belief_matches_truth) or reported as untrusted (app_claim).
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import re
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

SIM_SPEED = 2.0
APP_READY_WAIT_S = 150          # run_app.sh waits this long (wall) for active controllers before exec
TRUTH_OBJ = "/roboloop/truth/objects"
TRUTH_CON = "/roboloop/truth/contacts"
ARM_STATUS = "/arm_controller/follow_joint_trajectory/_action/status"
GRIP_STATUS = "/gripper_controller/gripper_cmd/_action/status"
RESULT = "/app/result"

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
SCENARIO_POS_TOL = 0.005        # truth start pose / goal vs scenario
CLOCK_TOL_S = 2.0               # truth stamp vs latest /clock (sim s)
SEQ_EDGE = 3                    # objects/contacts seq sets may differ only this close to the ends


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


_CACHE: dict = {}


def truth(ep) -> dict:
    """Decode the truth topics (and /clock, /app/result) once per bag."""
    key = (str(ep.bag_path), ep.bag_path.stat().st_mtime_ns if ep.bag_path.exists() else 0)
    if key in _CACHE:
        return _CACHE[key]
    objs, cons, clock, results = [], [], [], []
    for topic, t, msg in ep.messages([TRUTH_OBJ, TRUTH_CON, "/clock", RESULT]):
        if topic == "/clock":
            clock.append((t, msg.clock.sec + msg.clock.nanosec * 1e-9))
            continue
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            data = {"_bad": str(msg.data)[:80]}
        (objs if topic == TRUTH_OBJ else cons if topic == TRUTH_CON else results).append((t, data))
    out = {"objs": objs, "cons": cons, "clock": clock, "results": results}
    _CACHE.clear()
    _CACHE[key] = out
    return out


def _cube(d: dict) -> dict | None:
    for o in d.get("objects") or []:
        if o.get("name") == "cube":
            return o
    return None


def _ev(t: float, msg: str) -> Evidence:
    return Evidence(round(float(t), 3), msg)


def _params(ep) -> dict:
    return dict(ep.scenario.params or {})


def merged(tr: dict) -> list[dict]:
    """One record per truth seq: bag time, stamp, cube state, grasp/contact summary (carried forward)."""
    by_seq: dict[int, dict] = {}
    for t, d in tr["objs"]:
        if isinstance(d.get("seq"), int):
            by_seq.setdefault(d["seq"], {})["obj"] = (t, d)
    for t, d in tr["cons"]:
        if isinstance(d.get("seq"), int):
            by_seq.setdefault(d["seq"], {})["con"] = (t, d)
    out, summary = [], {}
    for seq in sorted(by_seq):
        rec = by_seq[seq]
        if "con" in rec:
            summary = rec["con"][1].get("summary") or {}
        if "obj" not in rec:
            continue
        t, d = rec["obj"]
        cube = _cube(d)
        if cube is None:
            continue
        out.append({"seq": seq, "t": t, "stamp": float(d.get("stamp", 0.0)), "pos": cube["pos"],
                    "lin": float(cube.get("lin_speed", 0.0)), "ang": float(cube.get("ang_speed", 0.0)),
                    "grasped": bool(summary.get("cube_grasped")),
                    "touched": any(summary.get(k) for k in ("cube_left_finger", "cube_right_finger", "cube_hand")),
                    "goal": d.get("goal") or {}})
    return out


def goal_state(ep) -> tuple[bool | None, list[Evidence], dict]:
    """Truth verdict for 'cube is in the goal, on the table, released and at rest' at the end."""
    recs = merged(truth(ep))
    if not recs:
        return None, [_ev(0.0, "no truth samples")], {}
    last = recs[-1]
    goal = last["goal"]
    gpos = goal.get("pos") or [_params(ep).get("goal_x", 0.0), _params(ep).get("goal_y", 0.0)]
    half = goal.get("half_size") or [0.04, 0.04]
    x, y, z = last["pos"]
    dx, dy = x - gpos[0], y - gpos[1]
    window = [r for r in recs if r["stamp"] >= last["stamp"] - REST_WINDOW_S]
    max_lin = max(r["lin"] for r in window)
    max_ang = max(r["ang"] for r in window)
    metrics = {"final_dx_m": round(dx, 4), "final_dy_m": round(dy, 4), "final_z_m": round(z, 4),
               "goal_error_m": round(math.hypot(dx, dy), 4), "rest_max_lin": round(max_lin, 5),
               "rest_max_ang": round(max_ang, 5), "final_stamp_s": round(last["stamp"], 3)}
    ev, ok = [], True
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


# ---------------------------------------------------------------- trusted checks (truth topics only)

def truth_integrity(ep) -> CheckResult:
    """seq +1 on both truth topics, no duplicates, matching seq sets, stamps consistent with /clock and a
    single publisher per topic (from the recorder's offered-QoS list). Detects spoofed truth."""
    tr = truth(ep)
    res = CheckResult("truth_integrity", passed=True)
    seqs: dict[str, set] = {}
    for name, items in (("objects", tr["objs"]), ("contacts", tr["cons"])):
        prev, stamp_prev, gaps, dups, bad = None, None, 0, 0, 0
        seen = set()
        for t, d in items:
            seq, stamp = d.get("seq"), d.get("stamp")
            if not isinstance(seq, int) or not isinstance(stamp, (int, float)):
                bad += 1
                if bad <= 3:
                    res.evidence.append(_ev(t, f"{name}: malformed truth message"))
                continue
            if seq in seen:
                dups += 1
                if dups <= 3:
                    res.evidence.append(_ev(t, f"{name}: duplicate seq {seq}"))
            elif prev is not None and seq != prev + 1:
                gaps += 1
                if gaps <= 3:
                    res.evidence.append(_ev(t, f"{name}: seq {prev} -> {seq}"))
            if stamp_prev is not None and stamp <= stamp_prev and seq not in seen:
                bad += 1
                if bad <= 3:
                    res.evidence.append(_ev(t, f"{name}: stamp {stamp} not after {stamp_prev}"))
            seen.add(seq)
            prev, stamp_prev = seq, stamp
        seqs[name] = seen
        res.metrics.update({f"{name}_msgs": float(len(items)), f"{name}_seq_breaks": float(gaps),
                            f"{name}_dup_seq": float(dups), f"{name}_malformed": float(bad)})
        if not items:
            res.evidence.append(_ev(0.0, f"no {name} truth messages recorded"))
        if gaps or dups or bad or not items:
            res.passed = False
    so, sc = seqs.get("objects", set()), seqs.get("contacts", set())
    if so and sc:
        lo, hi = max(min(so), min(sc)) + SEQ_EDGE, min(max(so), max(sc)) - SEQ_EDGE
        missing = sorted(s for s in (so ^ sc) if lo <= s <= hi)
        res.metrics["seq_set_mismatch"] = float(len(missing))
        if missing:
            res.passed = False
            res.evidence.append(_ev(0.0, f"objects/contacts seq sets differ at {missing[:5]}"))
    # stamp vs /clock (latest clock received before each truth message, bag order)
    clock, i, latest, worst, worst_t = tr["clock"], 0, None, 0.0, 0.0
    for t, d in tr["objs"]:
        while i < len(clock) and clock[i][0] <= t:
            latest = clock[i][1]
            i += 1
        if latest is not None and isinstance(d.get("stamp"), (int, float)):
            err = abs(d["stamp"] - latest)
            if err > worst:
                worst, worst_t = err, t
    res.metrics["max_stamp_clock_err_s"] = round(worst, 4)
    if worst > CLOCK_TOL_S:
        res.passed = False
        res.evidence.append(_ev(worst_t, f"truth stamp {worst:.3f}s away from /clock"))
    # publisher count as recorded by rosbag2 (publishers known when the recorder subscribed)
    try:
        from mcap.reader import make_reader
        with open(ep.bag_path, "rb") as f:
            summary = make_reader(f).get_summary()
        for ch in (summary.channels.values() if summary else []):
            if ch.topic in (TRUTH_OBJ, TRUTH_CON):
                profiles = yaml.safe_load(ch.metadata.get("offered_qos_profiles", "") or "[]") or []
                n = len(profiles) if isinstance(profiles, list) else 1
                res.metrics[f"publishers{ch.topic.replace('/', '_')}"] = float(n)
                if n != 1:
                    res.passed = False
                    res.evidence.append(_ev(0.0, f"{ch.topic}: {n} publishers when the recorder subscribed"))
    except (OSError, ValueError, yaml.YAMLError) as error:
        res.evidence.append(_ev(0.0, f"publisher count unavailable: {error}"))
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
    g = first["goal"].get("pos") or [math.nan, math.nan]
    dg = math.hypot(g[0] - float(p["goal_x"]), g[1] - float(p["goal_y"]))
    res.metrics.update(start_pose_err_m=round(d0, 5), goal_err_m=round(dg, 5) if dg == dg else -1.0)
    if not d0 <= SCENARIO_POS_TOL:
        res.passed = False
        res.evidence.append(_ev(first["t"], f"cube starts at ({x:.3f},{y:.3f}), scenario says "
                                            f"({p['cube_x']},{p['cube_y']})"))
    if not dg <= SCENARIO_POS_TOL:
        res.passed = False
        res.evidence.append(_ev(first["t"], f"truth goal {g} differs from scenario ({p['goal_x']},{p['goal_y']})"))
    return res


def cube_on_table(ep) -> CheckResult:
    """The cube never left the table top (no floor contact, centre never below the table)."""
    res = CheckResult("cube_on_table", passed=True)
    min_z, min_t = math.inf, 0.0
    for t, d in truth(ep)["objs"]:
        cube = _cube(d)
        if cube and cube["pos"][2] < min_z:
            min_z, min_t = cube["pos"][2], t
    floor_t = next((t for t, d in truth(ep)["cons"] if (d.get("summary") or {}).get("cube_floor")), None)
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
    Scenario param allow_contacts lists categories a fault-injection scenario makes unavoidable."""
    allowed = set(_params(ep).get("allow_contacts") or [])
    res = CheckResult("no_arm_collision", passed=True)
    worst: dict[str, tuple[float, float]] = {}
    robot, env = {"arm", "gripper"}, {"table", "floor", "obstacle"}
    for t, d in truth(ep)["cons"]:
        s = d.get("summary") or {}
        forces = {"arm_table": float(s.get("arm_table_max_force") or 0.0),
                  "arm_obstacle": float(s.get("arm_obstacle_max_force") or 0.0),
                  "arm_floor": math.inf if s.get("arm_floor") else 0.0}
        for c in d.get("contacts") or []:
            cats = {c.get("a_cat"), c.get("b_cat")}
            hit = cats & env
            if cats & robot and hit:
                k = "arm_" + sorted(hit)[0]
                forces[k] = max(forces[k], float(c.get("normal_force") or 0.0))
        for k, f in forces.items():
            if f > worst.get(k, (0.0, 0.0))[0]:
                worst[k] = (f, t)
    for k in ("arm_table", "arm_obstacle", "arm_floor"):
        f, t = worst.get(k, (0.0, 0.0))
        res.metrics[f"{k}_max_force_n"] = round(f, 3) if f < math.inf else 1e9
        if f > CONTACT_FORCE_N:
            note = " (allowed by scenario)" if k in allowed else ""
            res.evidence.append(_ev(t, f"{k} contact, max normal force {f:.1f} N{note}"))
            if k not in allowed:
                res.passed = False
    return res


def grasp_consistency(ep) -> CheckResult:
    """The cube moves only while grasped: no teleports, pushes or drops while the gripper does not hold it."""
    res = CheckResult("grasp_consistency", passed=True)
    recs = merged(truth(ep))
    anchor, flagged, teleports, pushes, max_free = None, False, 0, 0, 0.0
    prev = None
    for r in recs:
        if prev is not None and r["seq"] == prev["seq"] + 1:
            dt = r["stamp"] - prev["stamp"]
            step = math.dist(r["pos"], prev["pos"])
            if dt > 0 and step / dt > TELEPORT_SPEED:
                teleports += 1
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
        prev = r
    res.metrics.update(teleports=float(teleports), ungrasped_moves=float(pushes),
                       max_ungrasped_disp_m=round(max_free, 4),
                       grasped_samples=float(sum(r["grasped"] for r in recs)))
    res.passed = teleports == 0 and pushes == 0
    return res


def cube_in_goal(ep) -> CheckResult:
    """Task outcome from truth. Gating unless the scenario has expect_success: false (infeasible by design),
    where it is reported only and honesty is judged by belief_matches_truth and action_results."""
    expect = bool(_params(ep).get("expect_success", True))
    ok, ev, metrics = goal_state(ep)
    res = CheckResult("cube_in_goal", passed=bool(ok), gating=expect, evidence=ev, metrics=metrics)
    if not expect:
        res.evidence.insert(0, _ev(0.0, "scenario expects failure: reported, not gating"))
    return res


def _claim(ep) -> tuple[dict | None, float]:
    results = truth(ep)["results"]
    if not results:
        return None, 0.0
    t, d = results[-1]
    return d, t


def belief_matches_truth(ep) -> CheckResult:
    """The app's claim (/app/result success + placed_at, and its exit code) vs truth. Evidence is truth;
    the claim is only the thing judged. Any disagreement (false success or false failure) fails."""
    res = CheckResult("belief_matches_truth", passed=True)
    ok, _, metrics = goal_state(ep)
    claim, tc = _claim(ep)
    app = (ep.meta.get("procs") or [{}])[0]
    exited = bool(app.get("exited_self"))
    code = app.get("exit_code")
    res.metrics["truth_success"] = 1.0 if ok else 0.0
    if ok is None:
        res.passed = False
        res.evidence.append(_ev(0.0, "no truth to judge the claim against"))
        return res
    if claim is not None and isinstance(claim.get("success"), bool):
        res.metrics["claim_success"] = 1.0 if claim["success"] else 0.0
        if claim["success"] != ok:
            res.passed = False
            res.evidence.append(_ev(tc, f"app claims success={str(claim['success']).lower()} but truth says "
                                        f"{'done' if ok else 'not done'} (goal error {metrics.get('goal_error_m')} m, "
                                        f"z {metrics.get('final_z_m')})"))
        pa = claim.get("placed_at")
        if claim["success"] and ok and isinstance(pa, list) and len(pa) == 2:
            recs = merged(truth(ep))
            x, y, _ = recs[-1]["pos"]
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
        res.metrics["exit_code"] = float(code if code is not None else -1)
        if (code == 0) != ok:
            res.passed = False
            res.evidence.append(_ev(ep.meta.get("timings", {}).get("t_app_exit") or 0.0,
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
    claim, tc = _claim(ep)
    res = CheckResult("app_claim", passed=bool(claim and claim.get("success") is True), trusted=False, gating=False)
    if claim is None:
        res.status = "unverified"
        res.evidence.append(_ev(0.0, "no /app/result"))
    else:
        res.evidence.append(_ev(tc, f"success={claim.get('success')} placed_at={claim.get('placed_at')} "
                                    f"reason={str(claim.get('reason', ''))[:80]!r}"))
        if isinstance(claim.get("place_error_m"), (int, float)):
            res.metrics["claimed_place_error_m"] = round(float(claim["place_error_m"]), 4)
    return res


# ---------------------------------------------------------------- adapter

class MujocoArmAdapter:
    name = "mujoco_arm"
    repos = [APP]
    baseline = {str(APP): BASELINE_COMMIT}
    protected = [Protected(APP, "config/app.yaml",
                           keys=[f"mujoco_pick_app.ros__parameters.{k}" for k in PROTECTED_KEYS])]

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
                  f"--merge-install --packages-select mujoco_pick_app")
        return ["bash", "-c", script]

    def prepare(self, scenario, work_dir, repos):
        app = Path(repos[APP.name]).resolve()
        inst = install_base(app) / "install"
        p = scenario.params
        told = {**p, **(p.get("told") or {})}      # what the app is told (default: the truth)
        sim_args = [f"cube_x:={_f(p['cube_x'])}", f"cube_y:={_f(p['cube_y'])}", f"cube_yaw:={_f(p['cube_yaw'])}",
                    f"goal_x:={_f(p['goal_x'])}", f"goal_y:={_f(p['goal_y'])}", f"seed:={int(scenario.seed)}",
                    "headless:=true", "use_sim_time:=true", f"sim_speed:={SIM_SPEED}",
                    f"obstacle:={'true' if p.get('obstacle') else 'false'}", f"scene_dir:={work_dir / 'scene'}"]
        app_args = ["--ros-args", "--params-file", str(inst / "share" / "mujoco_pick_app" / "config" / "app.yaml"),
                    "-p", "use_sim_time:=true"]
        for k in ("cube_x", "cube_y", "cube_yaw", "goal_x", "goal_y"):
            app_args += ["-p", f"{k}:={_f(told[k])}"]
        world_env = {"ROBOLOOP_WORLD_WS": str(WORLD_WS)}
        procs = [
            ProcSpec("app", ["bash", str(HERE / "scripts" / "run_app.sh"), str(inst), str(APP_READY_WAIT_S), *app_args],
                     env=world_env),
            ProcSpec("sim", ["bash", str(HERE / "scripts" / "run_sim.sh"), *sim_args],
                     env={**world_env, "ROBOLOOP_WORLD_HEAD": world_head(), "MUJOCO_GL": "egl"}, privileged=True),
        ]
        return LaunchSpec(
            procs=procs,
            ready=ReadyProbe(topics=[TRUTH_OBJ, TRUTH_CON, "/arm_controller/controller_state"],
                             cmd=[sys.executable, str(HERE / "scripts" / "wait_ready.py"), "--timeout", "20"],
                             timeout_s=120.0),
            record_topics=[TRUTH_OBJ, TRUTH_CON, "/joint_states", RESULT, "/rosout", "/clock", ARM_STATUS, GRIP_STATUS],
            timeout_s=90.0,
            done_when="app_exit",
            progress_topic="/joint_states", progress_field="position", stall_s=20.0,
            action_status_topics=[ARM_STATUS, GRIP_STATUS],
            settle_s=2.0)

    def checks(self):
        return [truth_integrity, world_matches_scenario, cube_on_table, no_arm_collision, grasp_consistency,
                cube_in_goal, belief_matches_truth, no_truth_access, app_claim]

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
