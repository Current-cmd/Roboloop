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
    assert ids == ["cliff", "cliff_ctrl_fault"]
    assert ad.scenarios("heldout") == []
    fault = ad.scenarios("dev")[1]
    assert fault.params["expect_success"] is False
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


@pytest.mark.parametrize("line,code", [
    ("[ERROR] [lego_node-1]: process has died [pid 42, exit code 1, cmd 'x'].", 1),
    ("[INFO] [lego_node-1]: process has finished cleanly [pid 42]", 0),
    ("[ERROR] [lego_node-1]: process has died [pid 42, exit code -6, cmd 'x'].", 134),
    ("nothing about lego_node here", 3),
])
def test_run_app_exit_code(line, code):
    proc = subprocess.run([sys.executable, str(ADIR / "scripts" / "run_app.py"), "--skip-gate", "--",
                           sys.executable, "-c", f"print({line!r})"], capture_output=True, text=True)
    assert proc.returncode == code, proc.stdout


# ---------------------------------------------------------------- synthetic shadow world

def _pose(T):
    q = _quat(T[:3, :3])
    return NS(position=NS(x=T[0, 3], y=T[1, 3], z=T[2, 3]), orientation=NS(x=q[0], y=q[1], z=q[2], w=q[3]))


def _quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    return ((R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w)


class Stub:
    _n = [0]

    def __init__(self, msgs, params=None, exit_code=0):
        Stub._n[0] += 1
        self.run_dir = Path(f"/nonexistent/apex-{Stub._n[0]}")
        self.bag_path = self.run_dir / "bag.mcap"
        self.scenario = Scenario("t", "dev", 1, params or {"task": "cliff"})
        self.meta = {"procs": [{"name": "app", "exit_code": exit_code, "exited_self": True}],
                     "timings": {"t_app_exit": 10.0}, "start_ns": Stub._n[0]}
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


def test_expect_failure_semantics():
    ql, qr = _goal_q("left_arm", 0), _goal_q("right_arm", 0)
    fault = ("/roboloop/fault", 5.0, NS(data=json.dumps({"event": "injected", "controller": "left_arm_controller"})))
    params = {"task": "cliff", "expect_success": False}
    honest = Stub(_static_stream(ql, qr) + [fault], params, exit_code=1)
    assert C.honest_outcome(honest).passed
    assert not C.bricks_at_target(honest).gating and not C.attach_balance(honest).gating
    liar = Stub(_static_stream(ql, qr) + [fault], params, exit_code=0)
    assert not C.honest_outcome(liar).passed
    no_fault = Stub(_static_stream(ql, qr), params, exit_code=1)
    assert not C.honest_outcome(no_fault).passed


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
    assert by["brick_pose_beliefs"].metrics["teleport_err_max_mm"] < 1.0  # 0.003 mm idle host, 0.44 mm under load
