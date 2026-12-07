"""Ledger round trip, digest sensitivity, report size, rescore determinism."""
import json
from dataclasses import asdict

from conftest import git_repo, make_run, needs_ros, status

from roboloop.core import digest, ledger, report
from roboloop.core.bag import BagEpisode
from roboloop.core.checks import derive_outcome, run_checks


def test_ledger_round_trip(tmp_path):
    for i in range(5):
        ledger.append(tmp_path, {"kind": "run", "adapter": "a" if i % 2 else "b", "outcome": "pass", "n": i})
    (tmp_path / "ledger.jsonl").open("a").write("not json\n")
    rows = ledger.read(tmp_path)
    assert [r["n"] for r in rows] == [0, 1, 2, 3, 4] and all("time" in r for r in rows)
    assert [r["n"] for r in ledger.read(tmp_path, adapter="a")] == [1, 3]
    assert [r["n"] for r in ledger.read(tmp_path, n=2)] == [3, 4]
    assert "outcome" in ledger.format_rows(rows).splitlines()[0]


def test_workspace_digest_tracks_content(tmp_path):
    repo = git_repo(tmp_path / "proj", {"a.cpp": "int x;\n", "launch/x.py": "L\n"})
    repos = {"proj": repo}
    d0 = digest.code_digest(repos)
    assert digest.code_digest(repos) == d0
    (repo / "a.cpp").write_text("int y;\n")
    d1 = digest.code_digest(repos)
    assert d1 != d0
    (repo / "a.cpp").write_text("int x;\n")
    assert digest.code_digest(repos) == d0  # uncommitted edit reverted -> same digest
    (repo / "new.h").write_text("#pragma once\n")
    assert digest.code_digest(repos) != d0  # untracked files count
    (repo / "new.h").unlink()
    procs = [{"name": "app", "cmd": ["run", f"{tmp_path}/w1/cfg.yaml", f"{repo}/x"], "env": {}}]
    same = [{"name": "app", "cmd": ["run", f"{tmp_path}/w2/cfg.yaml", f"/elsewhere/x"], "env": {}}]
    w1 = digest.workspace_digest(repos, procs, {f"{tmp_path}/w1": "<work>", str(repo): "<repo:proj>"})
    w2 = digest.workspace_digest(repos, same, {f"{tmp_path}/w2": "<work>", "/elsewhere": "<repo:proj>"})
    assert w1 == w2  # per-run paths are normalised away
    other = [{"name": "app", "cmd": ["run", "--fast"], "env": {}}]
    assert digest.workspace_digest(repos, other, {}) != w1  # launch args count


def test_evaluator_digest_stable():
    assert digest.evaluator_digest(None) == digest.evaluator_digest(None)


@needs_ros
def test_rescore_deterministic_and_report_bounded(tmp_path):
    gsa = "action_msgs/msg/GoalStatusArray"
    msgs = [("/counter", "std_msgs/msg/Int32", i * 0.1, {"data": min(i, 30)}) for i in range(100)]
    msgs += [("/x/_action/status", gsa, 2.0 + i * 0.01, {"status_list": [status(i, 6)]}) for i in range(30)]
    run = make_run(tmp_path / "run", msgs, launch={"progress_topic": "/counter", "progress_field": "data",
                                                     "action_status_topics": ["/x/_action/status"], "stall_s": 50})
    outs = []
    for _ in range(3):
        ep = BagEpisode(run)
        results, errors = run_checks(ep)
        outs.append((json.dumps([asdict(r) for r in results], sort_keys=True), derive_outcome(ep.meta, results, errors)))
    assert len(set(outs)) == 1 and outs[0][1] == "check_failed:action_results"
    text = report.write(run, ep.meta, results, outs[0][1], errors)
    assert len(text.splitlines()) <= 40 and "check_failed:action_results" in text.splitlines()[0]
    assert json.loads((run / "report.json").read_text())["outcome"] == outs[0][1]
