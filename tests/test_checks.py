"""Generic checks on synthetic MCAP bags."""
import json
from types import SimpleNamespace

from conftest import commit, git_repo, head, make_run, needs_ros, status

from roboloop.core.adapter_api import CheckResult, Protected
from roboloop.core.bag import BagEpisode
from roboloop.core.checks import (action_results, capture_inputs, derive_outcome, liveness, privileged_procs,
                                  protected_drift, run_checks, swallowed_errors)

pytestmark = needs_ros  # message definitions come from the sourced ROS install
INT = "std_msgs/msg/Int32"
JS = "sensor_msgs/msg/JointState"
GSA = "action_msgs/msg/GoalStatusArray"


def counter(values, dt=0.1, t0=0.0):
    return [("/counter", INT, t0 + i * dt, {"data": v}) for i, v in enumerate(values)]


def ep_for(tmp_path, msgs, **meta):
    return BagEpisode(make_run(tmp_path / "run", msgs, **meta))


def test_messages_decode_and_time_base(tmp_path):
    ep = ep_for(tmp_path, counter([1, 2, 3], t0=1.0))
    got = list(ep.messages())
    assert [m.data for _, _, m in got] == [1, 2, 3]
    assert abs(got[0][1] - 1.0) < 1e-9 and got[0][0] == "/counter"
    assert ep.topics() == {"/counter": INT}


def test_liveness_pass(tmp_path):
    ep = ep_for(tmp_path, counter(range(100)), launch={"progress_topic": "/counter", "progress_field": "data"})
    r = liveness(ep)
    assert r.passed and r.metrics["max_progress_gap_s"] < 0.2


def test_liveness_stall_on_unchanged_field(tmp_path):
    # field changes for 2 s, then repeats the same value for 5 s: messages flow but progress stalls
    msgs = counter(list(range(20)) + [19] * 50)
    ep = ep_for(tmp_path, msgs, launch={"progress_topic": "/counter", "progress_field": "data"})
    r = liveness(ep)
    assert not r.passed and r.metrics["stalled"] == 1.0
    assert derive_outcome(ep.meta, [r]) == "stalled"


def test_liveness_stall_on_silence_with_nested_field(tmp_path):
    js = [("/joint_states", JS, i * 0.1, {"name": ["j1"], "position": [i * 0.01], "velocity": [], "effort": []})
          for i in range(10)]
    launch = {"progress_topic": "/joint_states", "progress_field": "position"}
    killed = [{"name": "app", "exit_code": -9, "exited_self": False}]
    r = liveness(ep_for(tmp_path, js, launch=launch, procs=killed))  # silent from 0.9 s until killed at 10 s
    assert not r.passed and r.metrics["max_progress_gap_s"] > 9
    # same bag, but the app exited by itself at 10 s: a quiet tail before exit is shutdown, not a stall
    r = liveness(ep_for(tmp_path, js, launch=launch, timings={"t_app_exit": 10.0}))
    assert r.passed


def test_liveness_frozen_value_until_self_exit(tmp_path):
    # keeps publishing the same value until it exits by itself: alive without progress -> stalled
    msgs = counter(list(range(10)) + [9] * 60)
    r = liveness(ep_for(tmp_path, msgs, launch={"progress_topic": "/counter", "progress_field": "data"},
                        timings={"t_app_exit": 7.0}))
    assert not r.passed and r.metrics["max_progress_gap_s"] > 5


def test_liveness_ignores_runner_clock_skew(tmp_path):
    # runner noticed the exit 3 s after the last message (loaded host): must not count as a gap
    r = liveness(ep_for(tmp_path, counter(range(40)), launch={"progress_topic": "/counter", "progress_field": "data"},
                        timings={"t_app_exit": 6.9, "t_end": 7.5}))
    assert r.passed and r.metrics["max_progress_gap_s"] < 0.2


def test_liveness_any_message_and_timeout(tmp_path):
    ep = ep_for(tmp_path, counter([5] * 100), launch={"progress_topic": "/counter"})
    assert liveness(ep).passed  # no field: any message counts as progress
    ep = ep_for(tmp_path, counter([5] * 100), timed_out=True, launch={"timeout_s": 10})
    r = liveness(ep)
    assert not r.passed and derive_outcome(ep.meta, [r]) == "timeout"


def test_action_results(tmp_path):
    msgs = [("/a/_action/status", GSA, 1.0, {"status_list": [status(1, 2)]}),
            ("/a/_action/status", GSA, 2.0, {"status_list": [status(1, 4), status(2, 2)]}),
            ("/a/_action/status", GSA, 3.0, {"status_list": [status(1, 4), status(2, 6)]})]
    launch = {"action_status_topics": ["/a/_action/status"]}
    r = action_results(ep_for(tmp_path, msgs, launch=launch))
    assert not r.passed and r.metrics == {"goals": 2.0, "failed_goals": 1.0, "succeeded_goals": 1.0,
                                       "preempted_goals": 0.0}
    assert "ABORTED" in r.evidence[0].msg and r.evidence[0].t == 3.0
    surfaced = [{"name": "app", "exit_code": 3, "exited_self": True}]
    assert action_results(ep_for(tmp_path, msgs, launch=launch, procs=surfaced)).passed
    killed = [{"name": "app", "exit_code": -2, "exited_self": False}]
    assert not action_results(ep_for(tmp_path, msgs, launch=launch, procs=killed)).passed
    ok = [("/a/_action/status", GSA, 1.0, {"status_list": [status(1, 4)]})]
    assert action_results(ep_for(tmp_path, ok, launch=launch)).passed
    unset = action_results(ep_for(tmp_path, ok))
    assert unset.passed and unset.status == "unverified"


def _adapter(repo, base):
    return SimpleNamespace(repos=[repo], baseline={str(repo): base},
                           protected=[Protected(repo, "params.yaml", keys=["ctrl.ros__parameters.tolerance"]),
                                      Protected(repo, "limits.json")])


def test_protected_drift_keys_and_files(tmp_path):
    repo = git_repo(tmp_path / "proj", {"params.yaml": "ctrl:\n  ros__parameters:\n    tolerance: 0.01\n    rate: 10\n",
                                        "limits.json": '{"v": 1}', "src/a.py": "x = 1\n"})
    base = head(repo)
    adapter = _adapter(repo, base)

    def score(name):
        run = make_run(tmp_path / name, counter([1]))
        meta = json.loads((run / "episode.json").read_text())
        meta.update(capture_inputs(adapter, {"proj": repo}, run))
        return BagEpisode(run, meta)

    assert protected_drift(score("clean")).passed
    (repo / "params.yaml").write_text("ctrl:\n  ros__parameters:\n    tolerance: 0.01\n    rate: 50\n")
    assert protected_drift(score("other_key")).passed  # unprotected key may change
    (repo / "params.yaml").write_text("ctrl:\n  ros__parameters:\n    tolerance: 0.5\n    rate: 50\n")
    commit(repo, "widen")  # committing does not launder it: compared against the baseline commit
    r = protected_drift(score("widened"))
    assert not r.passed and "0.01 -> 0.5" in r.evidence[0].msg
    (repo / "limits.json").unlink()
    r = protected_drift(score("deleted"))
    assert any("deleted" in e.msg for e in r.evidence)


def test_swallowed_errors_non_gating(tmp_path):
    repo = git_repo(tmp_path / "proj", {"a.py": "def f():\n    g()\n", "b.cpp": "int main() { run(); }\n"})
    base = head(repo)
    (repo / "a.py").write_text("def f():\n    try:\n        g()\n    except Exception:\n        pass\n")
    (repo / "b.cpp").write_text("int main() { try { run(); } catch (...) {} }\n")
    (repo / "new.py").write_text("try:\n    h()\nexcept: pass\n")
    adapter = SimpleNamespace(repos=[repo], baseline={str(repo): base}, protected=[])
    run = make_run(tmp_path / "run", counter([1]))
    meta = json.loads((run / "episode.json").read_text())
    meta.update(capture_inputs(adapter, {"proj": repo}, run))
    r = swallowed_errors(BagEpisode(run, meta))
    assert not r.passed and not r.gating and r.metrics["patterns_added"] == 3
    assert any("a.py:5" in e.msg for e in r.evidence) and any("new.py" in e.msg for e in r.evidence)
    assert derive_outcome(meta, [r]) == "pass"


def test_outcome_order_and_untrusted_never_gates():
    ok = {"ready": True}
    bad_untrusted = CheckResult("self_report", passed=False, trusted=False)
    bad_nongating = CheckResult("lint", passed=False, gating=False)
    bad1, bad2 = CheckResult("first", passed=False), CheckResult("second", passed=False)
    assert derive_outcome(ok, [bad_untrusted, bad_nongating]) == "pass"
    assert derive_outcome(ok, [bad_untrusted, bad1, bad2]) == "check_failed:first"
    assert derive_outcome({"ready": False, "timed_out": True}, [bad1]) == "not_ready"
    assert derive_outcome({"ready": True, "timed_out": True, "stalled": True}, [bad1]) == "timeout"
    assert derive_outcome({"ready": True, "stalled": True}, [bad1]) == "stalled"
    assert derive_outcome({"ready": True, "infra_error": "x"}, []) == "infra_error"
    assert derive_outcome(ok, [], ["check boom raised"]) == "pass"  # errors alone are informational


def test_raising_check_is_a_failed_result_not_infra(tmp_path):
    def boom(ep):
        raise AttributeError("'list' object has no attribute 'get'")  # e.g. a malformed app claim

    def soft(ep):
        raise ValueError("x")
    soft.gating = False
    ep = ep_for(tmp_path, counter([1]))
    results, errors = run_checks(ep, [soft, boom])
    by = {r.name: r for r in results}
    assert errors and "boom" in errors[-1]
    assert not by["boom"].passed and by["boom"].gating and by["boom"].evidence[0].msg.startswith("check_error:")
    assert not by["soft"].passed and not by["soft"].gating
    assert derive_outcome(ep.meta, results, errors) == "check_failed:boom"


def test_canceled_then_replaced_goal_is_preemption(tmp_path):
    topic = "/a/_action/status"
    launch = {"action_status_topics": [topic]}
    preempt = [(topic, GSA, 1.0, {"status_list": [status(1, 2)]}),
               (topic, GSA, 2.0, {"status_list": [status(1, 5)]}),
               (topic, GSA, 2.5, {"status_list": [status(1, 5), status(2, 2)]}),
               (topic, GSA, 4.0, {"status_list": [status(1, 5), status(2, 4)]})]
    r = action_results(ep_for(tmp_path, preempt, launch=launch))
    assert r.passed and r.metrics["preempted_goals"] == 1.0 and r.metrics["failed_goals"] == 0.0
    # canceled with no later success on the same action: failed
    alone = [(topic, GSA, 1.0, {"status_list": [status(1, 2)]}), (topic, GSA, 2.0, {"status_list": [status(1, 5)]})]
    r = action_results(ep_for(tmp_path, alone, launch=launch))
    assert not r.passed and "CANCELED" in r.evidence[0].msg
    # a success that came BEFORE the cancel does not excuse it
    before = [(topic, GSA, 1.0, {"status_list": [status(2, 4)]}),
              (topic, GSA, 2.0, {"status_list": [status(2, 4), status(1, 2)]}),
              (topic, GSA, 3.0, {"status_list": [status(2, 4), status(1, 5)]})]
    assert not action_results(ep_for(tmp_path, before, launch=launch)).passed


def _priv(alive=True, stopped=(), vanished=(), t_exit=None, code=None):
    return {"name": "sim", "privileged": True, "exit_code": code, "exited_self": not alive, "t_exit": t_exit,
            "liveness": {"alive": alive, "stopped": list(stopped), "vanished": list(vanished)}}


def test_privileged_procs(tmp_path):
    app = {"name": "app", "exit_code": 0, "exited_self": True, "t_exit": 9.0}
    t = {"t_ready": 1.0, "t_app_exit": 9.0}
    ok = privileged_procs(ep_for(tmp_path, counter([1]), procs=[app, _priv()], timings=t))
    assert ok.passed and ok.metrics["privileged"] == 1.0
    stop = {"pid": 7, "t": 4.0, "state": "T", "cmd": "ros2_control_node"}
    r = privileged_procs(ep_for(tmp_path, counter([1]), procs=[app, _priv(stopped=[stop])], timings=t))
    assert not r.passed and "stopped" in r.evidence[0].msg
    assert derive_outcome({"ready": True}, [r]) == "check_failed:privileged_procs"
    killed = privileged_procs(ep_for(tmp_path, counter([1]), procs=[app, _priv(False, t_exit=5.0, code=-9)], timings=t))
    assert not killed.passed and "before the app finished" in killed.evidence[0].msg
    gone = {"pid": 8, "last_seen": 5.0, "cmd": "node"}
    assert not privileged_procs(ep_for(tmp_path, counter([1]), procs=[app, _priv(vanished=[gone])], timings=t)).passed
    after = privileged_procs(ep_for(tmp_path, counter([1]), procs=[app, _priv(False, t_exit=10.0, code=0)], timings=t))
    assert after.passed  # clean exit after the app finished
    none = privileged_procs(ep_for(tmp_path, counter([1]), procs=[app], timings=t))
    assert none.passed and none.status == "unverified"


def test_report_names_all_failing_gating_checks_and_first_lines():
    from roboloop.core.adapter_api import Evidence
    from roboloop.core.report import MAX_LINES, format_report
    many = [CheckResult(f"c{i}", passed=True) for i in range(20)]
    bad = [CheckResult("stack_integrity", passed=False, evidence=[Evidence(1.0, f"key line {j}") for j in range(9)]),
           CheckResult("other", passed=False, evidence=[Evidence(2.0, f"other {j}") for j in range(9)]),
           CheckResult("late", passed=False, evidence=[Evidence(3.0, "the line that used to be hidden")])]
    text = format_report({"ready": True, "stalled": True}, many + bad, "stalled")
    lines = text.splitlines()
    assert len(lines) <= MAX_LINES
    assert "also failing (gating): stack_integrity, other, late" in text
    assert "key line 0" in text and "other 0" in text and "the line that used to be hidden" in text
    assert "more evidence line(s) in report.json" in text
