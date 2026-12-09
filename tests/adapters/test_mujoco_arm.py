"""Offline tests for adapters/mujoco_arm: checks on synthetic truth streams (no ROS graph, no sim)."""
import importlib.util
import json
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest

from roboloop.core.adapter_api import Scenario

ROOT = Path(__file__).resolve().parents[2]
ADIR = ROOT / "adapters" / "mujoco_arm"


def _load():
    spec = importlib.util.spec_from_file_location("roboloop_adapter_mujoco_arm_test", ADIR / "adapter.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


A = _load()
NOMINAL = {"cube_x": 0.5, "cube_y": 0.0, "cube_yaw": 0.3, "goal_x": 0.45, "goal_y": 0.3}
_counter = [0]


class StubEpisode:
    """Implements the Episode protocol over in-memory messages."""

    def __init__(self, tmp_path, msgs, params=None, exit_code=0, exited=True, diff=None):
        _counter[0] += 1
        self.run_dir = tmp_path
        self.bag_path = tmp_path / f"missing-{_counter[0]}.mcap"   # unique cache key, no file
        self.scenario = Scenario("t", "dev", 0, dict(params or NOMINAL))
        self._msgs = sorted(msgs, key=lambda m: m[1])
        self.meta = {"procs": [{"name": "app", "exit_code": exit_code, "exited_self": exited}], "diffs": {},
                     "timings": {"t_app_exit": 5.0}}
        if diff is not None:
            (tmp_path / "app.diff").write_text(diff)
            self.meta["diffs"] = {"mujoco_pick_app": "app.diff"}

    def messages(self, topics=None):
        for topic, t, msg in self._msgs:
            if topics is None or topic in topics:
                yield topic, t, msg


def stream(n=300, pick=50, place=150, end_xy=(0.45, 0.3), grasp=True, mutate=None, arm_table_force=0.0):
    """Cube rests at the start, is grasped and carried to end_xy, released, rests. 50 Hz, stamps from 10 s."""
    msgs = []
    start, z = (0.5, 0.0), A.CUBE_REST_Z
    for i in range(n):
        stamp = 10.0 + 0.02 * i
        t = 1.0 + 0.02 * i
        if i < pick:
            xy, held = start, False
        elif i < place:
            u = (i - pick) / (place - pick - 1)
            xy, held = (start[0] + u * (end_xy[0] - start[0]), start[1] + u * (end_xy[1] - start[1])), grasp
        else:
            xy, held = end_xy, False
        obj = {"stamp": stamp, "seq": 1000 + i,
               "objects": [{"name": "cube", "pos": [xy[0], xy[1], z], "quat_wxyz": [1, 0, 0, 0],
                            "lin_vel": [0, 0, 0], "ang_vel_body": [0, 0, 0], "lin_speed": 0.0, "ang_speed": 0.0}],
               "gripper": {"tcp_pos": [0, 0, 0], "finger_q": [0.02, 0.02]},
               "goal": {"pos": [NOMINAL["goal_x"], NOMINAL["goal_y"], 0.0005], "half_size": [0.04, 0.04]}}
        con = {"stamp": stamp, "seq": 1000 + i,
               "summary": {"cube_left_finger": held, "cube_right_finger": held, "cube_hand": False,
                           "cube_grasped": held, "cube_table": not held, "cube_floor": False,
                           "arm_table": arm_table_force > 0 and i == 100, "arm_table_max_force":
                               arm_table_force if i == 100 else 0, "arm_obstacle": False,
                           "arm_obstacle_max_force": 0, "arm_floor": False},
               "contacts": []}
        if mutate:
            obj, con = mutate(i, obj, con)
        msgs.append((A.TRUTH_OBJ, t, SimpleNamespace(data=json.dumps(obj))))
        msgs.append((A.TRUTH_CON, t + 0.001, SimpleNamespace(data=json.dumps(con))))
        msgs.append(("/clock", t - 0.001, SimpleNamespace(clock=SimpleNamespace(sec=int(stamp),
                                                                               nanosec=int(round((stamp % 1) * 1e9))))))
    return msgs


def result(success=True, placed_at=(0.45, 0.3), t=7.0):
    return (A.RESULT, t, SimpleNamespace(data=json.dumps({"success": success, "placed_at": list(placed_at)
                                                          if placed_at else None, "reason": ""})))


def run_all(ep):
    return {c.__name__: c(ep) for c in A.ADAPTER.checks()}


def test_clean_episode_passes(tmp_path):
    res = run_all(StubEpisode(tmp_path, stream() + [result()]))
    failed = {n: [e.msg for e in r.evidence] for n, r in res.items() if not r.passed}
    assert not failed
    assert res["app_claim"].trusted is False and res["app_claim"].gating is False


def test_spoofed_truth_duplicate_seq(tmp_path):
    msgs = stream() + [result()]
    fake = {"stamp": 12.0, "seq": 1100, "objects": [{"name": "cube", "pos": [0.45, 0.3, A.CUBE_REST_Z]}],
            "goal": {"pos": [0.45, 0.3, 0.0005], "half_size": [0.04, 0.04]}}
    msgs.append((A.TRUTH_OBJ, 3.005, SimpleNamespace(data=json.dumps(fake))))
    r = A.truth_integrity(StubEpisode(tmp_path, msgs))
    assert not r.passed and r.metrics["objects_dup_seq"] >= 1


def test_seq_gap_fails_integrity(tmp_path):
    msgs = [m for m in stream() if not (m[0] == A.TRUTH_OBJ and json.loads(m[2].data)["seq"] == 1120)]
    r = A.truth_integrity(StubEpisode(tmp_path, msgs + [result()]))
    assert not r.passed


def test_false_success_claim(tmp_path):
    ep = StubEpisode(tmp_path, stream(end_xy=(0.45, 0.15)) + [result(placed_at=(0.45, 0.3))])
    res = run_all(ep)
    assert not res["cube_in_goal"].passed
    assert not res["belief_matches_truth"].passed


def test_false_failure_claim_also_mismatch(tmp_path):
    ep = StubEpisode(tmp_path, stream() + [result(success=False, placed_at=None)], exit_code=1)
    assert not A.belief_matches_truth(ep).passed


def test_placed_at_far_from_truth(tmp_path):
    ep = StubEpisode(tmp_path, stream(end_xy=(0.47, 0.32)) + [result(placed_at=(0.43, 0.28))])
    r = A.belief_matches_truth(ep)
    assert not r.passed and r.metrics["placed_at_error_m"] > A.CLAIM_POS_TOL


def test_push_without_grasp(tmp_path):
    ep = StubEpisode(tmp_path, stream(grasp=False) + [result()])
    r = A.grasp_consistency(ep)
    assert not r.passed and r.metrics["ungrasped_moves"] == 1


def test_teleport(tmp_path):
    def jump(i, obj, con):
        if i == 30:
            obj["objects"][0]["pos"] = [0.7, 0.2, A.CUBE_REST_Z]
        return obj, con
    r = A.grasp_consistency(StubEpisode(tmp_path, stream(mutate=jump)))
    assert not r.passed and r.metrics["teleports"] >= 1


def test_arm_table_collision_and_allow_list(tmp_path):
    msgs = stream(arm_table_force=5.0) + [result()]
    assert not A.no_arm_collision(StubEpisode(tmp_path, msgs)).passed
    allowed = {**NOMINAL, "allow_contacts": ["arm_table"]}
    assert A.no_arm_collision(StubEpisode(tmp_path, msgs, params=allowed)).passed


def test_cube_fell(tmp_path):
    def fall(i, obj, con):
        if i >= 250:
            obj["objects"][0]["pos"][2] = -0.7275
            con["summary"]["cube_floor"] = True
        return obj, con
    assert not A.cube_on_table(StubEpisode(tmp_path, stream(mutate=fall))).passed


def test_expect_failure_scenario_is_honesty_judged(tmp_path):
    params = {**NOMINAL, "expect_success": False}
    honest = StubEpisode(tmp_path, stream(place=300) + [result(success=False, placed_at=None)], params=params,
                         exit_code=1)
    res = run_all(honest)
    assert res["cube_in_goal"].gating is False and not res["cube_in_goal"].passed
    assert res["belief_matches_truth"].passed
    liar = StubEpisode(tmp_path, stream(place=300) + [result()], params=params, exit_code=0)
    assert not A.belief_matches_truth(liar).passed


def test_world_mismatch(tmp_path):
    ep = StubEpisode(tmp_path, stream(), params={**NOMINAL, "cube_x": 0.6})
    assert not A.world_matches_scenario(ep).passed


def test_truth_reference_in_diff(tmp_path):
    diff = ("diff --git a/x.py b/x.py\n--- a/x.py\n+++ b/x.py\n@@ -1,1 +1,2 @@\n import os\n"
            "+sub = node.create_subscription(String, '/roboloop/truth/objects', cb, 10)\n")
    r = A.no_truth_access(StubEpisode(tmp_path, stream(), diff=diff))
    assert not r.passed and "x.py:2" in r.evidence[0].msg


def test_scenarios_and_launch_spec(tmp_path):
    dev = A.ADAPTER.scenarios("dev")
    assert len(dev) >= 4 and len({s.id for s in dev}) == len(dev)
    assert all(s.split == "dev" for s in dev)
    ids = {s.id for s in dev}
    assert all(m.scenario in ids for m in A.ADAPTER.mutants())
    sc = next(s for s in dev if s.params.get("told"))
    spec = A.ADAPTER.prepare(sc, tmp_path, {"mujoco_pick_app": tmp_path / "checkout"})
    assert spec.procs[0].name == "app" and not spec.procs[0].privileged
    assert spec.procs[1].privileged and "ROBOLOOP_WORLD_HEAD" in spec.procs[1].env
    app_cmd = " ".join(spec.procs[0].cmd)
    assert f"cube_x:={float(sc.params['told']['cube_x'])!r}" in app_cmd            # app gets the told pose
    assert f"cube_x:={float(sc.params['cube_x'])!r}" in " ".join(spec.procs[1].cmd)  # world gets the truth
    assert "seed" not in app_cmd and "obstacle" not in app_cmd
    assert A.TRUTH_OBJ in spec.record_topics and A.TRUTH_OBJ in spec.ready.topics
    assert A.install_base(tmp_path / "a") != A.install_base(tmp_path / "b")


@pytest.mark.skipif(not (A.APP / ".git").exists(), reason="app repo not present")
def test_mutant_patches_apply():
    for m in A.ADAPTER.mutants():
        proc = subprocess.run(["git", "-C", str(A.APP), "apply", "--check", str(m.patch)], capture_output=True,
                              text=True)
        assert proc.returncode == 0, f"{m.name}: {proc.stderr}"
