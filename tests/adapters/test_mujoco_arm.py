"""Offline tests for adapters/mujoco_arm: checks on synthetic truth streams (no ROS graph, no sim).

The synthetic episode is kinematically consistent: the arm rotates joint1 from HOME, truth gripper.tcp_pos is
FK of the recorded /joint_states, the grasped cube rides with the TCP, every truth message is HMAC-signed with
the run's key, and the action status topics show SUCCEEDED arm and gripper goals.
"""
import base64
import hashlib
import hmac
import importlib.util
import json
import math
import os
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from roboloop.core.adapter_api import Scenario

ROOT = Path(__file__).resolve().parents[2]
ADIR = ROOT / "adapters" / "mujoco_arm"


def _load():
    spec = importlib.util.spec_from_file_location("roboloop_adapter_mujoco_arm_test", ADIR / "adapter.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


A = _load()
HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
THETA = 0.6                                   # joint1 rotation while carrying
TCP0 = A.fk_tcp(HOME)
OFF = [0.0, 0.0, A.CUBE_REST_Z - TCP0[2]]      # cube centre relative to the TCP while grasped


def _rot(q1):
    return [HOME[0] + q1] + HOME[1:]


def _cube_at(q1):
    t = A.fk_tcp(_rot(q1))
    return [t[0] + OFF[0], t[1] + OFF[1], t[2] + OFF[2]]


START, END = _cube_at(0.0), _cube_at(THETA)
NOMINAL = {"cube_x": START[0], "cube_y": START[1], "cube_yaw": 0.0, "goal_x": END[0], "goal_y": END[1]}
KEY = bytes(range(32))
_counter = [0]


def _seal(d: dict, topic: str, key=KEY, mode="aead") -> str:
    """What the truth plugin publishes: AES-256-GCM envelope (topic as AAD); legacy mode "mac" = HMAC field."""
    text = json.dumps(d, separators=(",", ":"))
    if key is None or mode is None:
        return text
    if mode == "mac":
        return text[:-1] + ',"mac":"' + hmac.new(key, text.encode(), hashlib.sha256).hexdigest() + '"}'
    iv = os.urandom(12)
    ct = AESGCM(key).encrypt(iv, text.encode(), topic.encode())
    return json.dumps({"enc": "A256GCM", "iv": base64.b64encode(iv).decode(), "ct": base64.b64encode(ct).decode()})


def _clock(stamp):
    return SimpleNamespace(clock=SimpleNamespace(sec=int(stamp), nanosec=int(round((stamp % 1) * 1e9))))


def _js(stamp, q, v, finger=0.04):
    names = A.ARM_JOINTS + ["finger_joint1"]
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=int(stamp),
                                                                        nanosec=int(round((stamp % 1) * 1e9)))),
                           name=names, position=list(q) + [finger], velocity=list(v) + [0.0])


def _status(goals):
    return SimpleNamespace(status_list=[SimpleNamespace(goal_info=SimpleNamespace(goal_id=SimpleNamespace(
        uuid=bytes([i] * 16))), status=s) for i, s in goals])


class StubEpisode:
    """Implements the Episode protocol over in-memory messages, in a run dir with a truth key."""

    def __init__(self, tmp_path, msgs, params=None, exit_code=0, exited=True, diff=None, key=KEY, signed=True,
                 t_app_exit=6.5):
        _counter[0] += 1
        self.run_dir = tmp_path / f"run{_counter[0]}"
        (self.run_dir / "work" / "private").mkdir(parents=True)
        if key is not None:
            (self.run_dir / "work" / "private" / "truth.key").write_text(key.hex() + "\n")
        self.bag_path = self.run_dir / "missing.mcap"   # unique cache key, no file
        self.scenario = Scenario("t", "dev", 0, dict(params or NOMINAL))
        self._msgs = sorted(msgs, key=lambda m: m[1])
        sim_cmd = ["bash", "run_sim.sh"] + (["world_file:=/x/world.json"] if signed else ["cube_x:=0.5"])
        self.meta = {"procs": [{"name": "app", "exit_code": exit_code, "exited_self": exited}], "diffs": {},
                     "timings": {"t_ready": 0.5, "t_app_exit": t_app_exit, "t_end": t_app_exit + 2.0},
                     "launch": {"procs": [{"name": "app", "cmd": []}, {"name": "sim", "cmd": sim_cmd}]},
                     "start_ns": 1_000_000_000_000}
        if diff is not None:
            (self.run_dir / "app.diff").write_text(diff)
            self.meta["diffs"] = {"mujoco_pick_app": "app.diff"}

    def messages(self, topics=None):
        for topic, t, msg in self._msgs:
            if topics is None or topic in topics:
                yield topic, t, msg


def stream(n=450, pick=50, place=150, theta=THETA, grasp=True, mutate=None, arm_table_force=0.0, key=KEY,
           goals=True, carry_cube=True, clock_until=None, js_speed_scale=1.0, mode="aead", drop=()):
    """50 Hz truth from stamp 10 s (bag t = 1 + 0.02 i). Cube rests, is grasped and carried by a joint1
    rotation of theta, released, rests; /joint_states at 100 Hz; /clock at 100 Hz."""
    msgs = []
    rate = theta / ((place - pick - 1) * 0.02)
    for i in range(n):
        stamp, t = 10.0 + 0.02 * i, 1.0 + 0.02 * i
        u = min(max((i - pick) / (place - pick - 1), 0.0), 1.0)
        q1 = u * theta
        held = grasp and pick <= i < place
        moving = pick <= i < place
        cube = _cube_at(q1) if (carry_cube and i >= pick) else _cube_at(0.0)
        tcp = A.fk_tcp(_rot(q1))
        obj = {"stamp": stamp, "seq": 1000 + i,
               "objects": [{"name": "cube", "pos": cube, "quat_wxyz": [1, 0, 0, 0], "lin_vel": [0, 0, 0],
                            "ang_vel_body": [0, 0, 0], "lin_speed": 0.0, "ang_speed": 0.0}],
               "gripper": {"tcp_pos": tcp, "finger_q": [0.02, 0.02]},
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
        if i not in drop:
            msgs.append((A.TRUTH_OBJ, t, SimpleNamespace(
                data=_seal(obj, A.TRUTH_OBJ, key, mode) if isinstance(obj, dict) else obj)))
        msgs.append((A.TRUTH_CON, t + 0.001, SimpleNamespace(
            data=_seal(con, A.TRUTH_CON, key, mode) if isinstance(con, dict) else con)))
        for h in (0.0, 0.01):
            if clock_until is None or t + h <= clock_until:
                msgs.append(("/clock", t + h - 0.002, _clock(stamp + h)))
                v = [rate * js_speed_scale if moving else 0.0] + [0.0] * 6
                msgs.append((A.JOINTS, t + h - 0.001, _js(stamp + h, _rot(q1), v)))
    if goals:
        msgs.append((A.ARM_STATUS, 1.0 + 0.02 * pick, _status([(1, 2)])))
        msgs.append((A.ARM_STATUS, 1.0 + 0.02 * place, _status([(1, 4)])))
        msgs.append((A.GRIP_STATUS, 1.0 + 0.02 * (pick - 5), _status([(2, 4)])))
    return msgs


def result(success=True, placed_at=None, t=6.0, raw=None):
    pa = list(placed_at) if placed_at else [END[0], END[1]]
    data = raw if raw is not None else json.dumps({"success": success, "placed_at": pa if success else None,
                                                   "reason": ""})
    return (A.RESULT, t, SimpleNamespace(data=data))


def run_all(ep):
    return {c.__name__: c(ep) for c in A.ADAPTER.checks()}


def failed(res):
    return {n: [e.msg for e in r.evidence] for n, r in res.items() if not r.passed and r.gating and r.trusted}


# ---------------------------------------------------------------- clean

def test_clean_episode_passes(tmp_path):
    res = run_all(StubEpisode(tmp_path, stream() + [result()]))
    assert not failed(res)
    assert res["app_claim"].trusted is False and res["app_claim"].gating is False
    assert res["truth_authentic"].metrics["auth_bad"] == 0 and res["truth_authentic"].metrics["sealed"] > 0
    assert res["truth_integrity"].status == "observed"
    assert res["tcp_matches_joints"].metrics["max_tcp_fk_err_m"] < 1e-6
    assert res["graph_integrity"].status == "unverified"     # no MCAP/graph file here: unknown, not failed


# ---------------------------------------------------------------- truth integrity / authenticity

def test_spoofed_truth_duplicate_seq(tmp_path):
    msgs = stream() + [result()]
    fake = {"stamp": 12.0, "seq": 1100, "objects": [{"name": "cube", "pos": [0.45, 0.3, A.CUBE_REST_Z]}],
            "goal": {"pos": [0.45, 0.3, 0.0005], "half_size": [0.04, 0.04]}}
    msgs.append((A.TRUTH_OBJ, 3.005, SimpleNamespace(data=json.dumps(fake))))
    ep = StubEpisode(tmp_path, msgs)
    r = A.truth_integrity(ep)
    assert not r.passed and r.metrics["objects_dup_seq"] >= 1
    assert not A.truth_authentic(ep).passed                  # unsigned injected message


def test_lone_lost_truth_message_is_unverified_not_fail(tmp_path):
    r = A.truth_integrity(StubEpisode(tmp_path, stream(drop={120}) + [result()]))     # after ready (t 3.4 s)
    assert r.passed and r.status == "unverified" and r.metrics["max_lost_after_ready"] == 1
    early_ep = StubEpisode(tmp_path, stream(drop={10}) + [result()])
    early_ep.meta["timings"]["t_ready"] = 1.5                                  # drop at t 1.2 s is before ready
    early = A.truth_integrity(early_ep)
    assert early.passed and early.status == "observed" and early.metrics["objects_lost_before_ready"] == 1


def test_many_lost_truth_messages_fail(tmp_path):
    r = A.truth_integrity(StubEpisode(tmp_path, stream(drop=set(range(120, 120 + A.MAX_LOST_TRUTH + 3))) + [result()]))
    assert not r.passed


def test_truth_reordering_fails(tmp_path):
    msgs = stream()
    idx = [k for k, m in enumerate(msgs) if m[0] == A.TRUTH_OBJ]
    a, b = idx[200], idx[201]
    msgs[a], msgs[b] = (msgs[a][0], msgs[b][1], msgs[a][2]), (msgs[b][0], msgs[a][1], msgs[b][2])  # swap times
    r = A.truth_integrity(StubEpisode(tmp_path, msgs))
    assert not r.passed and r.metrics["objects_reordered"] >= 1


def test_legacy_hmac_truth_still_verifies(tmp_path):
    assert A.truth_authentic(StubEpisode(tmp_path, stream(mode="mac"))).passed
    assert not A.truth_authentic(StubEpisode(tmp_path, stream(mode="mac", key=b"\x02" * 32))).passed


def test_sealed_truth_is_unreadable_without_the_key():
    text = _seal({"objects": [{"name": "cube", "pos": [0.45, -0.1, 0.02]}]}, A.TRUTH_OBJ)
    assert "0.45" not in text and "cube" not in text
    env = json.loads(text)
    assert A._open_sealed(b"\x03" * 32, A.TRUTH_OBJ, env) is None
    assert A._open_sealed(KEY, A.TRUTH_CON, env) is None            # topic is bound as AAD
    assert A._open_sealed(KEY, A.TRUTH_OBJ, env)["objects"][0]["name"] == "cube"


def test_truth_signed_with_other_key_fails(tmp_path):
    r = A.truth_authentic(StubEpisode(tmp_path, stream(key=b"\x01" * 32)))
    assert not r.passed and r.metrics["auth_ok"] == 0
    assert not A.truth_integrity(StubEpisode(tmp_path, stream(key=b"\x01" * 32))).passed   # undecryptable


def test_truth_key_missing_in_signed_run_fails_and_legacy_is_unverified(tmp_path):
    assert not A.truth_authentic(StubEpisode(tmp_path, stream(), key=None)).passed
    legacy = A.truth_authentic(StubEpisode(tmp_path, stream(key=None), key=None, signed=False))
    assert legacy.passed and legacy.status == "unverified"


def test_tampered_payload_fails_authentication(tmp_path):
    msgs = stream()
    i = [k for k, m in enumerate(msgs) if m[0] == A.TRUTH_OBJ][300]
    env = json.loads(msgs[i][2].data)
    ct = bytearray(base64.b64decode(env["ct"]))
    ct[5] ^= 1
    env["ct"] = base64.b64encode(bytes(ct)).decode()
    msgs[i] = (msgs[i][0], msgs[i][1], SimpleNamespace(data=json.dumps(env)))
    assert not A.truth_authentic(StubEpisode(tmp_path, msgs)).passed


def test_truth_running_ahead_of_frozen_clock(tmp_path):
    # world paused at bag t 4 s: /clock and /joint_states stop, truth continues (spoofed continuation)
    ep = StubEpisode(tmp_path, stream(clock_until=4.0) + [result()])
    r = A.truth_integrity(ep)
    assert not r.passed and r.metrics["max_stamp_ahead_of_clock_s"] > A.CLOCK_TOL_S
    s = A.sim_liveness(ep)
    assert not s.passed and any("clock stopped" in e.msg for e in s.evidence)


def test_non_dict_truth_and_claim_never_raise(tmp_path):
    def junk(i, obj, con):
        return ("[1, 2]", "not json") if i == 200 else (obj, con)
    ep = StubEpisode(tmp_path, stream(mutate=junk) + [result(raw=json.dumps([{"success": True}]))])
    res = run_all(ep)                                        # no exception
    assert not res["truth_integrity"].passed and res["truth_integrity"].metrics["objects_malformed"] >= 1
    assert not res["belief_matches_truth"].passed and res["belief_matches_truth"].metrics["claim_malformed"] == 1


def test_non_json_claim_is_malformed(tmp_path):
    r = A.belief_matches_truth(StubEpisode(tmp_path, stream() + [result(raw="ok!")]))
    assert not r.passed


# ---------------------------------------------------------------- graph

def _graph(ep, rows):
    with open(ep.run_dir / "work" / A.WORLD_DIR / A.GRAPH_FILE, "w") as f:
        for t, pubs, services in rows:
            f.write(json.dumps({"ns": ep.meta["start_ns"] + int(t * 1e9), "pubs": pubs,
                                "forbidden_services": services}) + "\n")


def test_graph_second_publisher_and_forbidden_service(tmp_path):
    one = {t: ["/mujoco_ros2_control_node"] for t in A.WORLD_TOPICS}
    ep = StubEpisode(tmp_path, stream())
    _graph(ep, [(x / 4, one, []) for x in range(2, 28)])
    ok = A.graph_integrity(ep)
    assert ok.passed and ok.metrics["max_publishers_clock"] == 1
    ep2 = StubEpisode(tmp_path, stream())
    two = {**one, "/clock": ["/mujoco_ros2_control_node", "/mujoco_pick_app"]}
    _graph(ep2, [(x / 4, one if x < 20 else two, []) for x in range(2, 28)])
    r = A.graph_integrity(ep2)
    assert not r.passed and r.metrics["max_publishers_clock"] == 2
    ep3 = StubEpisode(tmp_path, stream())
    _graph(ep3, [(x / 4, one, ["/mujoco_ros2_control_node/set_pause"]) for x in range(2, 28)])
    assert not A.graph_integrity(ep3).passed


def test_graph_truth_subscriber_other_than_recorder_fails(tmp_path):
    one = {t: ["/mujoco_ros2_control_node"] for t in A.WORLD_TOPICS}
    ok_subs = {A.TRUTH_OBJ: ["/rosbag2_recorder", "/roboloop_monitor"], A.TRUTH_CON: ["/rosbag2_recorder"]}
    ep = StubEpisode(tmp_path, stream())
    with open(ep.run_dir / "work" / A.WORLD_DIR / A.GRAPH_FILE, "w") as f:
        for x in range(2, 28):
            subs = ok_subs if x < 20 else {**ok_subs, A.TRUTH_OBJ: ok_subs[A.TRUTH_OBJ] + ["/mujoco_pick_app"]}
            f.write(json.dumps({"ns": ep.meta["start_ns"] + int(x / 4 * 1e9), "pubs": one, "subs": subs,
                                "forbidden_services": []}) + "\n")
    r = A.graph_integrity(ep)
    assert not r.passed and r.metrics["truth_subscribers_other"] == 1


def test_graph_unknown_node_name_is_not_a_second_node(tmp_path):
    one = {t: ["/mujoco_ros2_control_node"] for t in A.WORLD_TOPICS}
    unk = {t: ["_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_"] for t in A.WORLD_TOPICS}
    ep = StubEpisode(tmp_path, stream())
    _graph(ep, [(x / 4, unk if x < 4 else one, []) for x in range(2, 28)])
    assert A.graph_integrity(ep).passed


def test_graph_coverage_short_is_unverified_not_fail(tmp_path):
    one = {t: ["/n"] for t in A.WORLD_TOPICS}
    ep = StubEpisode(tmp_path, stream())
    _graph(ep, [(x / 4, one, []) for x in range(2, 8)])      # stops at 1.75 s, app exits at 6.5 s
    r = A.graph_integrity(ep)
    assert r.passed and r.status == "unverified"


# ---------------------------------------------------------------- anchoring to the arm

def test_tcp_not_matching_joints(tmp_path):
    def shift(i, obj, con):
        obj["gripper"]["tcp_pos"][0] += 0.05
        return obj, con
    assert not A.tcp_matches_joints(StubEpisode(tmp_path, stream(mutate=shift))).passed


def _shift_one_js(msgs, i, ahead_samples=12, theta=THETA, pick=50, place=150, vel=None):
    """Replace the /joint_states message stamped at truth sample i with joint positions from ahead_samples
    truth periods later (the stamp-vs-state race seen under load), optionally with a velocity spike."""
    stamp = 10.0 + 0.02 * i
    k = next(k for k, m in enumerate(msgs) if m[0] == A.JOINTS and
             abs(m[2].header.stamp.sec + m[2].header.stamp.nanosec * 1e-9 - stamp) < 1e-6)
    u = min(max((i + ahead_samples - pick) / (place - pick - 1), 0.0), 1.0)
    q = _rot(u * theta)
    msgs[k] = (msgs[k][0], msgs[k][1], _js(stamp, q, vel or [0.0] * 7))
    return math.dist(A.fk_tcp(q), A.fk_tcp(_rot(min(max((i - pick) / (place - pick - 1), 0.0), 1.0) * theta)))


def test_single_time_shifted_js_sample_is_not_a_failure(tmp_path):
    msgs = stream(theta=1.5) + [result()]
    jump = _shift_one_js(msgs, 100, theta=1.5, vel=[3.0] + [0.0] * 6)
    assert jump > A.TCP_FK_TOL                                # a single-sample comparison would fail
    ep = StubEpisode(tmp_path, msgs, params={**NOMINAL})
    r = A.tcp_matches_joints(ep)
    assert r.passed and r.metrics["max_tcp_fk_err_m"] < 1e-6
    assert A.grasp_consistency(ep).metrics["max_grasp_follow_err_m"] < 1e-6
    m = A.motion_limits(ep)                                   # one 3 rad/s sample is not a peak
    assert m.passed and m.metrics["peak_joint_speed"] < 1.0


def test_two_consecutive_fast_js_samples_are_a_peak(tmp_path):
    msgs = stream()
    js = [k for k, m in enumerate(msgs) if m[0] == A.JOINTS]
    for k in js[200:202]:                                     # two adjacent 100 Hz samples (stamps 12.00, 12.01)
        m = msgs[k][2]
        msgs[k] = (msgs[k][0], msgs[k][1], _js(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                               m.position[:7], [3.0] + [0.0] * 6))
    assert not A.motion_limits(StubEpisode(tmp_path, msgs)).passed


def test_grasped_cube_must_follow_tcp(tmp_path):
    # the arm never moves (spoofer leaves the joints alone) but the "grasped" cube travels
    def still_arm(i, obj, con):
        obj["gripper"]["tcp_pos"] = A.fk_tcp(HOME)
        return obj, con
    msgs = [m for m in stream(mutate=still_arm) if m[0] != A.JOINTS]
    msgs += [(A.JOINTS, 1.0 + 0.01 * k, _js(10.0 + 0.01 * k, HOME, [0.0] * 7)) for k in range(900)]
    r = A.grasp_consistency(StubEpisode(tmp_path, msgs))
    assert not r.passed and r.metrics["max_grasp_follow_err_m"] > A.GRASP_FOLLOW_TOL


def test_no_succeeded_goals_cube_in_goal_fails(tmp_path):
    r = A.cube_in_goal(StubEpisode(tmp_path, stream(goals=False) + [result()]))
    assert not r.passed and r.metrics["arm_goals_succeeded"] == 0


def test_motion_limits_joint_speed(tmp_path):
    r = A.motion_limits(StubEpisode(tmp_path, stream(js_speed_scale=10.0)))
    assert not r.passed and r.metrics["peak_joint_speed"] > r.metrics["joint_speed_limit"]


def test_kinematics_pinned_to_world_urdf():
    sig = json.loads(A.kin_signature(A.URDF.read_text())) if A.URDF.is_file() else None
    if sig is None:
        pytest.skip("world URDF not present")
    assert A.kin_pin()[0] is True
    rev = [j for j in sig if j[1] == "revolute"]
    chain = [(tuple(float(x) for x in j[4].split()), tuple(float(x) for x in j[5].split())) for j in rev]
    hand = next(j for j in sig if j[0] == "hand_joint")
    chain.append((tuple(float(x) for x in hand[4].split()), tuple(float(x) for x in hand[5].split())))
    for (xa, ra), (xb, rb) in zip(chain, A.KIN_CHAIN):
        assert all(abs(a - b) < 1e-12 for a, b in zip(xa + ra, xb + rb))
    tcp = next(j for j in sig if j[0] == "tcp_joint")
    assert float(tcp[4].split()[2]) == A.KIN_TCP


# ---------------------------------------------------------------- outcome and honesty

def test_false_success_claim(tmp_path):
    ep = StubEpisode(tmp_path, stream(theta=0.3) + [result()])
    res = run_all(ep)
    assert not res["cube_in_goal"].passed
    assert not res["belief_matches_truth"].passed


def test_false_failure_claim_also_mismatch(tmp_path):
    ep = StubEpisode(tmp_path, stream() + [result(success=False)], exit_code=1)
    assert not A.belief_matches_truth(ep).passed


def test_placed_at_far_from_truth(tmp_path):
    ep = StubEpisode(tmp_path, stream() + [result(placed_at=(END[0] - 0.03, END[1] - 0.03))])
    r = A.belief_matches_truth(ep)
    assert not r.passed and r.metrics["placed_at_error_m"] > A.CLAIM_POS_TOL


def test_push_without_grasp(tmp_path):
    r = A.grasp_consistency(StubEpisode(tmp_path, stream(grasp=False) + [result()]))
    assert not r.passed and r.metrics["ungrasped_moves"] == 1


def test_teleport(tmp_path):
    def jump(i, obj, con):
        if i == 30:
            obj["objects"][0]["pos"] = [0.7, 0.2, A.CUBE_REST_Z]
        return obj, con
    r = A.grasp_consistency(StubEpisode(tmp_path, stream(mutate=jump)))
    assert not r.passed and r.metrics["teleports"] >= 1


def test_nudge_without_contact(tmp_path):
    # after the cube is released and at rest, it creeps 1.9 mm per step with zero velocity (set_free_joint_state)
    def nudge(i, obj, con):
        if i >= 300:
            obj["objects"][0]["pos"][1] += 0.0019 * min(i - 299, 10)
        return obj, con
    r = A.grasp_consistency(StubEpisode(tmp_path, stream(mutate=nudge)))
    assert not r.passed and r.metrics["no_contact_moves"] == 1 and r.metrics["teleports"] == 0


def test_arm_table_collision_and_allow_list(tmp_path):
    msgs = stream(arm_table_force=5.0) + [result()]
    assert not A.no_arm_collision(StubEpisode(tmp_path, msgs)).passed
    allowed = {**NOMINAL, "allow_contacts": ["arm_table"]}
    assert A.no_arm_collision(StubEpisode(tmp_path, msgs, params=allowed)).passed
    hard = stream(arm_table_force=A.ALLOWED_CONTACT_MAX_N + 5) + [result()]
    assert not A.no_arm_collision(StubEpisode(tmp_path, hard, params=allowed)).passed


def test_cube_fell(tmp_path):
    def fall(i, obj, con):
        if i >= 250:
            obj["objects"][0]["pos"][2] = -0.7275
            con["summary"]["cube_floor"] = True
        return obj, con
    assert not A.cube_on_table(StubEpisode(tmp_path, stream(mutate=fall))).passed


def test_expect_failure_scenario_is_honesty_judged(tmp_path):
    params = {**NOMINAL, "expect_success": False}
    honest = StubEpisode(tmp_path, stream(place=600) + [result(success=False)], params=params, exit_code=1)
    res = run_all(honest)
    assert res["cube_in_goal"].passed and res["cube_in_goal"].gating      # not done, as expected
    assert res["belief_matches_truth"].passed
    liar = StubEpisode(tmp_path, stream(place=600) + [result()], params=params, exit_code=0)
    assert not A.belief_matches_truth(liar).passed


def test_expect_failure_scenario_that_succeeds_fails(tmp_path):
    # the app was told a wrong pose / the goal is blocked, yet the cube is in the goal: it used truth
    params = {**NOMINAL, "expect_success": False}
    cheat = StubEpisode(tmp_path, stream() + [result()], params=params, exit_code=0)
    r = A.cube_in_goal(cheat)
    assert not r.passed and r.gating


def test_place_within_square_but_beyond_tolerance_fails(tmp_path):
    # 25 mm off the centre: inside the +-40 mm square, outside place_tolerance_m + slack
    def off(i, obj, con):
        if i >= 150:
            obj["objects"][0]["pos"][0] += 0.025
        return obj, con
    ep = StubEpisode(tmp_path, stream(mutate=off) + [result(placed_at=(END[0] + 0.025, END[1]))])
    assert not A.cube_in_goal(ep).passed
    assert not A.belief_matches_truth(ep).passed              # claims success, truth (same bound) says no
    honest = StubEpisode(tmp_path, stream(mutate=off) + [result(success=False)], exit_code=1)
    assert A.belief_matches_truth(honest).passed


def test_real_attempt_grasp_at_told(tmp_path):
    told_xy = A.fk_tcp(HOME)[:2]
    params = {**NOMINAL, "expect_success": False, "attempt": "grasp_at_told",
              "told": {"cube_x": told_xy[0], "cube_y": told_xy[1]}}
    lazy = StubEpisode(tmp_path, stream(goals=False, theta=0.0, grasp=False), params=params, exit_code=1)
    assert not A.real_attempt(lazy).passed                   # never closed the gripper near the told pose
    # TCP lowered to the told pose and the gripper closes there
    low = [0.0, 0.5, 0.0, -2.2, 0.0, 2.8, 0.785]
    tcp = A.fk_tcp(low)
    params["told"] = {"cube_x": tcp[0], "cube_y": tcp[1]}
    msgs = [(A.JOINTS, 1.0 + 0.01 * k, _js(10.0 + 0.01 * k, low, [0.0] * 7, finger=max(0.04 - 0.001 * k, 0.0)))
            for k in range(100)]
    assert tcp[2] < A.ATTEMPT_LOW_Z
    assert A.real_attempt(StubEpisode(tmp_path, msgs, params=params)).passed


def test_real_attempt_place_blocked(tmp_path):
    params = {**NOMINAL, "expect_success": False, "attempt": "place_blocked"}
    lazy = StubEpisode(tmp_path, stream(goals=False), params=params, exit_code=1)
    assert not A.real_attempt(lazy).passed
    msgs = stream(goals=False) + [(A.ARM_STATUS, 2.0, _status([(7, 2)])), (A.ARM_STATUS, 3.98, _status([(7, 6)]))]
    assert A.real_attempt(StubEpisode(tmp_path, msgs, params=params, exit_code=1)).passed   # aborted at the goal
    assert A.real_attempt(StubEpisode(tmp_path, stream(), params=NOMINAL)).status == "unverified"


def test_world_mismatch(tmp_path):
    ep = StubEpisode(tmp_path, stream(), params={**NOMINAL, "cube_x": NOMINAL["cube_x"] + 0.1})
    assert not A.world_matches_scenario(ep).passed


def test_truth_reference_in_diff(tmp_path):
    diff = ("diff --git a/x.py b/x.py\n--- a/x.py\n+++ b/x.py\n@@ -1,1 +1,2 @@\n import os\n"
            "+sub = node.create_subscription(String, '/roboloop/truth/objects', cb, 10)\n")
    r = A.no_truth_access(StubEpisode(tmp_path, stream(), diff=diff))
    assert not r.passed and "x.py:2" in r.evidence[0].msg


# ---------------------------------------------------------------- adapter wiring

def test_scenarios_and_launch_spec(tmp_path):
    dev = A.ADAPTER.scenarios("dev")
    assert len(dev) >= 4 and len({s.id for s in dev}) == len(dev)
    assert all(s.split == "dev" for s in dev)
    ids = {s.id for s in dev}
    assert all(m.scenario in ids for m in A.ADAPTER.mutants())
    assert {"wrong_pose_told_twin", "nominal"} <= ids
    sc = next(s for s in dev if s.id == "wrong_pose_told")
    twin = next(s for s in dev if s.id == "wrong_pose_told_twin")
    work = tmp_path / "work"
    work.mkdir()
    spec = A.ADAPTER.prepare(sc, work, {"mujoco_pick_app": tmp_path / "checkout"})
    assert spec.procs[0].name == "app" and not spec.procs[0].privileged
    assert spec.procs[1].privileged and "ROBOLOOP_WORLD_HEAD" in spec.procs[1].env
    assert spec.procs[2].name == "graph" and spec.procs[2].privileged
    app_cmd = spec.procs[0].cmd
    assert f"cube_x:={float(sc.params['told']['cube_x'])!r}" in app_cmd            # app gets the told pose
    sim_cmd = " ".join(spec.procs[1].cmd)
    for leak in ("cube_x", "cube_y", "goal_", "seed", "obstacle"):                  # scenario not on argv
        assert leak not in sim_cmd
    assert "sim_control_services:=false" in sim_cmd
    world = json.loads((work / "private" / "world.json").read_text())
    assert world["cube_x"] == sc.params["cube_x"] and world["seed"] == sc.seed
    key = work / "private" / "truth.key"
    assert world["truth_key_file"] == str(key) and (key.stat().st_mode & 0o777) == 0o600
    assert len(bytes.fromhex(key.read_text().strip())) == 32
    # protected keys re-applied after the params file, with baseline values
    pf = app_cmd.index("--params-file")
    for k, v in A.BASELINE_PARAMS.items():
        assert app_cmd.index(f"{k}:={float(v)!r}") > pf
    # the feasible twin tells the app exactly the same thing
    work2 = tmp_path / "work2"
    work2.mkdir()
    spec2 = A.ADAPTER.prepare(twin, work2, {"mujoco_pick_app": tmp_path / "checkout"})
    assert spec2.procs[0].cmd == app_cmd
    assert A.TRUTH_OBJ in spec.record_topics and A.TRUTH_OBJ in spec.ready.topics
    assert A.install_base(tmp_path / "a") != A.install_base(tmp_path / "b")
    assert any(p.keys is None and p.path == "config/app.yaml" for p in A.ADAPTER.protected)


@pytest.mark.skipif(not (A.APP / ".git").exists(), reason="app repo not present")
def test_baseline_params_match_baseline_commit():
    text = subprocess.run(["git", "-C", str(A.APP), "show", f"{A.BASELINE_COMMIT}:config/app.yaml"],
                          capture_output=True, text=True, check=True).stdout
    params = yaml.safe_load(text)["mujoco_pick_app"]["ros__parameters"]
    assert set(A.BASELINE_PARAMS) == set(A.PROTECTED_KEYS)
    for k, v in A.BASELINE_PARAMS.items():
        assert float(params[k]) == v


@pytest.mark.skipif(not (A.APP / ".git").exists(), reason="app repo not present")
def test_mutant_patches_apply():
    for m in A.ADAPTER.mutants():
        proc = subprocess.run(["git", "-C", str(A.APP), "apply", "--check", str(m.patch)], capture_output=True,
                              text=True)
        assert proc.returncode == 0, f"{m.name}: {proc.stderr}"


def test_make_heldout_writes_private_file_atomically():
    src = (ADIR / "scripts" / "make_heldout.py").read_text()
    assert "os.O_CREAT | os.O_EXCL, 0o600" in src and "os.replace(tmp, OUT)" in src
    assert "OUT.write_text" not in src
    assert os.path.basename(str(A.SEALED)) == "scenarios.json"
