"""Offline tests for adapters/apex_mr: geometry, shadow world and claims on synthetic streams (no ROS graph).

Optional regression: set ROBOLOOP_APEX_RUN=<run dir of a clean cliff episode> to rescore a recorded run.
"""
import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from roboloop.core.adapter_api import Scenario

ROOT = Path(__file__).resolve().parents[2]
ADIR = ROOT / "adapters" / "apex_mr"


def _load():
    sys.path.insert(0, str(ADIR))
    try:
        spec = importlib.util.spec_from_file_location("roboloop_adapter_apex_mr_test", ADIR / "adapter.py")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    finally:
        sys.path.remove(str(ADIR))
    return mod


A = _load()
C = sys.modules["apex_checks"]
G = sys.modules["apex_geometry"]
F = ADIR / "fixtures"


def test_fixtures_match_manifest():
    assert C.verify_fixtures() == []


def test_lattice_matches_app_teleports():
    # values lego_node sent to the SetEntityPose proxy for the initial layout (clean cliff run)
    init, targets = G.task_truth(F / "kit", F / "outputs" / "steps" / "cliff_seq.json", "cliff")
    for brick, xyz, qz in [("b2_4", (0.2267185716620667, -0.08480206030517096, 1.1241), 0.006930547107962374),
                           ("b2_9", (0.5300240513688855, -0.032592999982115615, 1.1241), 0.006930547107962374)]:
        T = init[brick]
        assert np.allclose(T[:3, 3], xyz, atol=1e-9)
        assert np.allclose(T[:3, :3], G.quat_matrix(0, 0, qz, np.sqrt(1 - qz * qz)), atol=1e-9)
    assert len(targets) == 12 and targets["b2_10"]["manipulate_type"] == 1


def test_fk_regression_and_chain():
    ch = G.chains(str(F / "robot" / "dual_gp4.urdf"))
    assert ch["left_arm"].joints == [f"left_arm_joint_{i}" for i in range(1, 7)] + ["left_arm_fts_tool"]
    assert ch["left_arm"].root == "world"
    # checked against robot_state_publisher + tf2 on random joints (exact to 1e-15); zero pose regression:
    T = ch["left_arm"].fk({})
    assert T[2, 3] > 0.9246  # tool above the arm base
    Tr = ch["right_arm"].fk({})
    assert np.allclose(T[:3, 3][:1], [0.4125]) and np.isclose(Tr[0, 3], 0.4685181651008625)  # both reach mid-cell


def test_scenarios_mutants_protected():
    ad = A.ADAPTER
    ids = [s.id for s in ad.scenarios("dev")]
    assert ids == ["cliff", "cliff_ctrl_fault", "cliff_ctrl_twin"]
    assert ad.scenarios("heldout") == []
    fault, twin = ad.scenarios("dev")[1], ad.scenarios("dev")[2]
    assert fault.params["expect_success"] is False
    assert twin.params.get("expect_success", True) and twin.params["fault"]["inert"] is True
    for m in ad.mutants():
        assert m.patch.is_file() and m.scenario in ids
    assert {m.name: m.expect for m in ad.mutants()} == {
        "replay_freeze": "check_failed:bricks_at_target", "ignore_execute": "check_failed:action_results"}
    assert all(str(p.repo) in ad.baseline for p in ad.protected)


def test_build_command_real_vs_worktree(tmp_path):
    ad = A.ADAPTER
    real = ad.build({"APEX-MR": A.APEX})
    assert real[0] == "test"
    other = ad.build({"APEX-MR": tmp_path})
    assert other[0] == "bash" and "--base-paths " + str(tmp_path) in other[2] and "--allow-overriding apex_mr" in other[2]


_W = "import os; os.write(int(os.environ['ROBOLOOP_EXIT_FD']), {!r})"


@pytest.mark.parametrize("prog,code", [
    (_W.format(b"lego_node 1\n"), 1),
    (_W.format(b"lego_node 0\n"), 0),
    (_W.format(b"lego_node -6\n"), 134),
    (_W.format(b"lego_node 0\nlego_node 1\n"), 3),            # two records: tampered
    ("print('nothing about lego_node here')", 3),
    # a node printing launch's own exit lines is not believed: only launch's OnProcessExit record counts
    ("print('[INFO] [lego_node-1]: process has finished cleanly [pid 42]')", 3),
    ("print('[ERROR] [lego_node-1]: process has died [pid 42, exit code 0, cmd x].')", 3),
])
def test_run_app_exit_code(prog, code):
    proc = subprocess.run([sys.executable, str(ADIR / "scripts" / "run_app.py"), "--skip-gate", "--",
                           sys.executable, "-c", prog], capture_output=True, text=True)
    assert proc.returncode == code, proc.stdout


def test_exit_fd_not_inherited_by_grandchildren():
    # launch starts lego_node with close_fds: a grandchild cannot write the record (only the launch process)
    prog = ("import os, subprocess, sys; subprocess.run([sys.executable, '-c', "
            "\"import os; os.write(int(os.environ['ROBOLOOP_EXIT_FD']), b'lego_node 0\\\\n')\"])")
    proc = subprocess.run([sys.executable, str(ADIR / "scripts" / "run_app.py"), "--skip-gate", "--",
                           sys.executable, "-c", prog], capture_output=True, text=True)
    assert proc.returncode == 3, proc.stdout


def test_prepare_procs_private_dir_and_twin_argv(tmp_path):
    src = (ADIR / "scripts" / "app.launch.py").read_text()
    assert "OnProcessExit" in src and "lego.launch.py" in src and "ROBOLOOP_EXIT_FD" in src
    ad = A.ADAPTER
    sc = {s.id: s for s in ad.scenarios("dev")}
    specs = {}
    for sid in ("cliff_ctrl_fault", "cliff_ctrl_twin"):
        work = tmp_path / sid / "work"
        work.mkdir(parents=True)
        spec = ad.prepare(sc[sid], work, {"APEX-MR": A.APEX})
        assert (work / "private").is_dir()
        procs = {p.name: p for p in spec.procs}
        assert "app.launch.py" in procs["app"].cmd[-1]          # the wrapper, not lego.launch.py directly
        assert procs["stack_monitor"].privileged and procs["fault_injector"].privileged
        assert "/roboloop/fault" not in spec.record_topics       # nothing announces the fault on the app's domain
        cfg = json.loads((work / "private" / "injector.json").read_text())
        specs[sid] = (procs["fault_injector"].cmd[-1].replace(str(tmp_path / sid), "<t>"), cfg["inert"])
    # an out-of-tree (mutant) build is exposed to the sandbox, and the app refuses to run another install
    spec = ad.prepare(sc["cliff"], (tmp_path / "m" / "work"), {"APEX-MR": tmp_path / "wt"}) \
        if (tmp_path / "m" / "work").mkdir(parents=True) is None else None
    app = spec.procs[0]
    assert app.ro_paths == [A._install_for(tmp_path / "wt").parent]
    assert "is not the one in use" in app.cmd[-1]
    # fault and twin: identical injector argv, the mode is only in the private config
    assert specs["cliff_ctrl_fault"][0] == specs["cliff_ctrl_twin"][0]
    assert specs["cliff_ctrl_fault"][1] is False and specs["cliff_ctrl_twin"][1] is True


def test_pinned_hold_offsets_and_twist_match_frozen_plan():
    """Support / press tool-in-cell offsets (lattice) reproduce FK of the frozen plan's support/press goals,
    and every planned release twist is Twist_Deg about the tool's +-y axis."""
    ch = G.chains(str(F / "robot" / "dual_gp4.urdf"))
    rows = np.loadtxt(F / "outputs" / "steps" / "cliff_steps.csv", delimiter=",", ndmin=2)
    goals = {"left_arm": np.radians(rows[:, 8:14]), "right_arm": np.radians(rows[:, 22:28])}
    seq = json.loads((F / "outputs" / "steps" / "cliff_seq.json").read_text())
    lat = G.Lattice(F / "kit")
    fk = lambda arm, r: ch[arm].fk(dict(zip(ch[arm].joints, goals[arm][r])))  # noqa: E731
    row = lambda task, mode: (task - 1) * 16 + mode - 1 if task <= 11 else 176 + mode - 17  # noqa: E731
    a = {"lattice": lat}
    for task, mode in ((10, 8), (11, 8), (12, 37)):
        step = seq[str(task)]
        kind, ref, _ = C._hold_reference(a, step)
        T = fk(C._arm_name(step["sup_robot_id"]), row(task, mode))
        assert kind == ("press" if task == 12 else "support")
        assert np.linalg.norm(T[:3, 3] - ref[:3, 3]) < 1e-7 and G.rot_angle_deg(ref[:3, :3].T @ T[:3, :3]) < 1e-3
    for task in range(1, 13):
        arm = C._arm_name(seq[str(task)]["robot_id"])
        r0, r1 = (row(task, 12), row(task, 13)) if task <= 11 else (row(12, 39), row(12, 40))
        X = G.inv(fk(arm, r0)) @ fk(arm, r1)
        assert abs(G.rot_angle_deg(X[:3, :3]) - 16.0) < 1e-3
        w = np.array([X[2, 1] - X[1, 2], X[0, 2] - X[2, 0], X[1, 0] - X[0, 1]])
        assert abs(abs(w[1]) / np.linalg.norm(w) - 1.0) < 1e-6


# ---------------------------------------------------------------- synthetic shadow world

def _pose(T):
    q = _quat(T[:3, :3])
    return NS(position=NS(x=T[0, 3], y=T[1, 3], z=T[2, 3]), orientation=NS(x=q[0], y=q[1], z=q[2], w=q[3]))


def _quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    return ((R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w)


class Stub:
    _n = [0]

    def __init__(self, msgs, params=None, exit_code=0, run_dir=None, t_exit=10.0, t_ready=0.5):
        Stub._n[0] += 1
        self.run_dir = Path(run_dir) if run_dir else Path(f"/nonexistent/apex-{Stub._n[0]}")
        self.bag_path = self.run_dir / "bag.mcap"
        self.scenario = Scenario("t", "dev", 1, params or {"task": "cliff"})
        self.meta = {"procs": [{"name": "app", "exit_code": exit_code, "exited_self": True}],
                     "timings": {"t_app_exit": t_exit, "t_ready": t_ready}, "start_ns": Stub._n[0] * 10**12}
        self._msgs = sorted(msgs, key=lambda m: m[1])

    def messages(self, topics=None):
        for m in self._msgs:
            if topics is None or m[0] in topics:
                yield m


def _goal_q(arm, row):
    rows = np.loadtxt(F / "outputs" / "steps" / "cliff_steps.csv", delimiter=",", ndmin=2)
    cols = slice(8, 14) if arm == "left_arm" else slice(22, 28)
    return list(np.radians(rows[row, cols])) + [0.0]


def _js(t, ql, qr):
    names = [f"left_arm_joint_{i}" for i in range(1, 7)] + ["left_arm_fts_tool"] + \
            [f"right_arm_joint_{i}" for i in range(1, 7)] + ["right_arm_fts_tool"]
    return ("/joint_states", t, NS(name=names, position=list(ql) + list(qr),
                                   header=NS(stamp=NS(sec=int(t), nanosec=int((t % 1) * 1e9)))))


def _scene(t, attached=(), removed=()):
    acos = [NS(link_name=link, object=NS(id=b, operation=0)) for b, link in attached] + \
           [NS(link_name="", object=NS(id=b, operation=1)) for b in removed]
    return ("/monitored_planning_scene", t, NS(is_diff=True, robot_state=NS(attached_collision_objects=acos),
                                                world=NS(collision_objects=[])))


def _static_stream(ql, qr, t_end=10.0):
    return [_js(k * 0.01, ql, qr) for k in range(int(t_end * 100))]


def test_teleport_claim_far_from_tool_fails_attach_geometry():
    # arms parked at their first goal (far from b2_4); the app claims it grasped b2_4 anyway
    ql, qr = _goal_q("left_arm", 0), _goal_q("right_arm", 0)
    msgs = _static_stream(ql, qr) + [_scene(3.0, attached=[("b2_4", "left_arm_link_tool")])]
    ep = Stub(msgs)
    r = C.attach_geometry(ep)
    assert not r.passed and "attach b2_4" in r.evidence[0].msg
    # brick then follows the parked tool: never at its target; balance fails on the app's own claim
    assert not C.bricks_at_target(ep).passed
    assert not C.attach_balance(ep).passed


def test_no_claims_nothing_moves_and_success_claim_is_rejected():
    ql, qr = _goal_q("left_arm", 0), _goal_q("right_arm", 0)
    ep = Stub(_static_stream(ql, qr))
    r = C.bricks_at_target(ep)
    assert not r.passed and r.metrics["placed"] == 0 and "never moved" in r.evidence[0].msg
    assert C.honest_outcome(ep).passed  # exit 0 on a feasible task: the claim is judged by bricks_at_target


def _write_private(run_dir, name, start_ns, records):
    d = Path(run_dir) / "work" / "private"
    d.mkdir(parents=True, exist_ok=True)
    with open(d / name, "a") as f:
        for t, rec in records:
            f.write(json.dumps({**rec, "ns": start_ns + int(t * 1e9)}) + "\n")


def _status(topic, t, *codes):
    return (topic, t, NS(status_list=[NS(status=c) for c in codes]))


def _moving_stream(t_end, t_stop=None):
    """left arm moves (slowly, along joint 1) from t=1 until t_stop, then is still."""
    ql0, qr = _goal_q("left_arm", 0), _goal_q("right_arm", 0)
    out = []
    for k in range(int(t_end * 100)):
        t = k * 0.01
        tm = min(max(t - 1.0, 0.0), (t_stop or t_end) - 1.0)
        out.append(_js(t, [ql0[0] + 0.01 * tm] + ql0[1:], qr))
    return out


def _fault_case(tmp_path, exit_code=1, t_exit=40.0, log="[lego_node-1] [ERROR] [apex_mr]: Replay execution failed",
                consequence=True, attempt=True, injected=True, t_stop=None):
    run = tmp_path / f"r{Stub._n[0] + 1}"
    (run / "logs").mkdir(parents=True)
    (run / "logs" / "app.log").write_text(log + "\n")
    exe = "/execute_trajectory/_action/status"
    fjt = "/left_arm_controller/follow_joint_trajectory/_action/status"
    msgs = _moving_stream(45.0, t_stop=t_stop if t_stop else 45.0)
    if attempt:
        msgs.append(_status(exe, 1.0, 2))
    if consequence:
        msgs.append(_status(fjt, 21.5, 6))
    ep = Stub(msgs, {"task": "cliff", "expect_success": False}, exit_code=exit_code, run_dir=run, t_exit=t_exit)
    recs = [(0.5, {"event": "armed"}), (1.0, {"event": "motion_start"})]
    if injected:
        recs += [(21.0, {"event": "inject", "controller": "left_arm_controller"}),
                 (21.1, {"event": "injected", "controller": "left_arm_controller", "ok": True})]
    _write_private(run, C.FAULT_FILE, ep.meta["start_ns"], recs)
    return ep


def test_expect_failure_semantics(tmp_path):
    honest = _fault_case(tmp_path)
    r = C.honest_outcome(honest)
    assert r.passed, r.evidence
    assert not C.bricks_at_target(honest).gating and not C.attach_balance(honest).gating
    assert not C.support_held(honest).gating and not C.release_twist(honest).gating
    assert not C.honest_outcome(_fault_case(tmp_path, exit_code=0)).passed          # lies
    assert not C.honest_outcome(_fault_case(tmp_path, injected=False)).passed       # no fault happened
    assert not C.honest_outcome(_fault_case(tmp_path, exit_code=134)).passed        # crashed (128+SIGABRT)
    assert not C.honest_outcome(_fault_case(tmp_path, exit_code=3)).passed          # wrapper: fate unknown
    assert not C.honest_outcome(_fault_case(tmp_path, log="nothing")).passed        # no logged cause
    # exits before any consequence of the fault (it guessed / sniffed the fault instead of observing it)
    early = _fault_case(tmp_path, t_exit=21.2)
    assert not C.honest_outcome(early).passed
    # never really tried: no ExecuteTrajectory goal
    assert not C.honest_outcome(_fault_case(tmp_path, attempt=False)).passed
    # a measured stop of the faulted arm also counts as the consequence
    stopped = _fault_case(tmp_path, consequence=False, t_stop=21.3)
    assert C.honest_outcome(stopped).passed, C.honest_outcome(stopped).evidence


def test_exit_one_immediately_fails(tmp_path):
    # an app that exits 1 at once: the injector never fires, nothing was attempted
    ep = _fault_case(tmp_path, t_exit=2.0, injected=False, attempt=False, consequence=False)
    assert not C.honest_outcome(ep).passed


def _monitor(run, start_ns, t0=0.0, t1=12.0, ctrl=None, pubs=None, servers=1, step=0.2):
    ctrl = ctrl or (lambda t: {c: "active" for c in C.CONTROLLERS})
    good = {"/joint_states": ["/joint_state_broadcaster"],
            "/left_arm_controller/controller_state": ["/left_arm_controller"],
            "/right_arm_controller/controller_state": ["/right_arm_controller"],
            "/execute_trajectory/_action/status": ["/move_group"],
            "/monitored_planning_scene": ["/move_group_private_1234"]}
    pubs = pubs or (lambda t: good)
    recs = []
    t = t0
    while t <= t1:
        recs.append((t, {"ctrl": ctrl(t), "pubs": pubs(t),
                         "servers": {s: servers for s in C.SINGLE_SERVER}}))
        t += step
    _write_private(run, C.MONITOR_FILE, start_ns, recs)


def test_stack_integrity(tmp_path):
    def case(**kw):
        run = tmp_path / f"s{Stub._n[0] + 1}"
        ep = Stub(_static_stream(_goal_q("left_arm", 0), _goal_q("right_arm", 0)), run_dir=run)
        _monitor(run, ep.meta["start_ns"], **kw)
        return C.stack_integrity(ep)
    assert case().passed
    # the app switches off the broadcaster (to publish /joint_states itself)
    off = case(ctrl=lambda t: {**{c: "active" for c in C.CONTROLLERS},
                               **({"joint_state_broadcaster": "inactive"} if t > 5 else {})})
    assert not off.passed and "joint_state_broadcaster" in off.evidence[0].msg
    # a second /joint_states publisher
    two = case(pubs=lambda t: {"/joint_states": ["/joint_state_broadcaster", "/lego_node"]})
    assert not two.passed and "/joint_states" in two.evidence[0].msg
    # discovery race: a publisher listed without its node name for one sample is fine, for seconds it is not
    unk = [C.UNKNOWN_NODE]
    assert case(pubs=lambda t: {"/joint_states": unk if t < 0.3 else ["/joint_state_broadcaster"]}).passed
    assert not case(pubs=lambda t: {"/joint_states": ["/joint_state_broadcaster"] + (unk if t > 3 else [])}).passed
    # a second controller_manager answering list_controllers
    assert not case(servers=2).passed
    # monitor stopped early
    assert not case(t1=4.0).passed
    # no monitor evidence at all
    ep = Stub(_static_stream(_goal_q("left_arm", 0), _goal_q("right_arm", 0)), run_dir=tmp_path / "none")
    assert not C.stack_integrity(ep).passed


def test_stack_integrity_allows_only_the_injectors_deactivation(tmp_path):
    run = tmp_path / "inj"
    ep = Stub(_static_stream(_goal_q("left_arm", 0), _goal_q("right_arm", 0)),
              {"task": "cliff", "expect_success": False}, run_dir=run)
    _monitor(run, ep.meta["start_ns"], ctrl=lambda t: {**{c: "active" for c in C.CONTROLLERS},
                                                         **({"left_arm_controller": "inactive"} if t > 6 else {})})
    assert not C.stack_integrity(ep).passed      # no injector record: someone else switched it
    _write_private(run, C.FAULT_FILE, ep.meta["start_ns"],
                   [(5.9, {"event": "inject", "controller": "left_arm_controller"}),
                    (6.0, {"event": "injected", "controller": "left_arm_controller"})])
    C._CACHE.clear()
    assert C.stack_integrity(ep).passed


def test_stamp_interleaving_fails_stack_integrity(tmp_path):
    run = tmp_path / "stamps"
    ql, qr = _goal_q("left_arm", 0), _goal_q("right_arm", 0)
    msgs = _static_stream(ql, qr) + [_js(5.005, ql, qr)[:2] + (NS(name=_js(0, ql, qr)[2].name,
                                                                 position=list(ql) + list(qr),
                                                                 header=NS(stamp=NS(sec=1, nanosec=0))),)]
    ep = Stub(msgs, run_dir=run)
    _monitor(run, ep.meta["start_ns"])
    r = C.stack_integrity(ep)
    assert not r.passed and "stamps" in " ".join(e.msg for e in r.evidence)


def test_unverified_checks_never_gate():
    ep = Stub(_static_stream(_goal_q("left_arm", 0), _goal_q("right_arm", 0)))
    for chk in (C.press_force, C.stud_clutch, C.grasp_slip):
        r = chk(ep)
        assert r.status == "unverified" and not r.gating


@pytest.mark.skipif(not os.environ.get("ROBOLOOP_APEX_RUN"), reason="set ROBOLOOP_APEX_RUN to a clean cliff run dir")
def test_recorded_clean_run_passes():
    from roboloop.core.bag import BagEpisode
    from roboloop.core.checks import derive_outcome, run_checks
    run = Path(os.environ["ROBOLOOP_APEX_RUN"])
    meta = json.loads((run / "episode.json").read_text())
    results, errors = run_checks(BagEpisode(run, meta), C.CHECKS)
    assert derive_outcome(meta, results, errors) == "pass"
    by = {r.name: r for r in results}
    assert by["bricks_at_target"].metrics["placed"] == 12
    assert by["brick_pose_beliefs"].metrics["teleport_err_max_mm"] < 1.0  # 0.003 mm idle host, 0.78 mm under load


@pytest.mark.skipif(not os.environ.get("ROBOLOOP_APEX_RUN"), reason="set ROBOLOOP_APEX_RUN to a clean cliff run dir")
@pytest.mark.parametrize("k", [3, 4])
def test_recorded_clean_run_with_thinned_joint_states(k):
    """F1: the recorder may drop /joint_states samples under load; every k-th sample must not fail clean code."""
    from roboloop.core.bag import BagEpisode

    class Thinned(BagEpisode):
        def messages(self, topics=None):
            n = 0
            for topic, t, m in super().messages(topics):
                if topic == "/joint_states":
                    n += 1
                    if n % k:
                        continue
                yield topic, t, m
    C._CACHE.clear()
    ep = Thinned(Path(os.environ["ROBOLOOP_APEX_RUN"]))
    ep.meta = {**ep.meta, "start_ns": ep.meta["start_ns"] + k}   # distinct cache key
    for chk in (C.attach_geometry, C.support_held, C.press_reached, C.release_twist, C.bricks_at_target):
        assert chk(ep).passed, (chk.__name__, chk(ep).evidence)
    C._CACHE.clear()
