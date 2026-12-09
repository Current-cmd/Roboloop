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


def test_ledger_hash_chain_detects_edits(tmp_path):
    (tmp_path / "ledger.jsonl").write_text('{"kind": "legacy", "n": -1}\n')  # pre-chain row
    for i in range(4):
        ledger.append(tmp_path, {"kind": "run", "n": i})
    assert ledger.check_chain(tmp_path) == (4, 1, [])
    lines = (tmp_path / "ledger.jsonl").read_text().splitlines()
    lines[2] = lines[2].replace('"n": 1', '"n": 7')  # flip a result in the middle
    (tmp_path / "ledger.jsonl").write_text("\n".join(lines) + "\n")
    chained, legacy, problems = ledger.check_chain(tmp_path)
    assert problems and "line 4" in problems[0]
    del lines[2]  # deleting a row also breaks it
    (tmp_path / "ledger.jsonl").write_text("\n".join(lines) + "\n")
    assert ledger.check_chain(tmp_path)[2]


def test_digest_covers_ignored_files_and_export(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOLOOP_SCRATCH", str(tmp_path / "scratch"))
    repo = git_repo(tmp_path / "proj", {"pkg/a.py": "A\n", ".gitignore": "log/\n*.bin\n"})
    d0 = digest.code_digest({"proj": repo})
    (repo / "pkg" / "log").mkdir()
    (repo / "pkg" / "log" / "hidden.py").write_text("evil\n")  # git-ignored, but colcon would install it
    d1 = digest.code_digest({"proj": repo})
    assert d1 != d0 and "pkg/log/hidden.py" in digest.digest_files(repo)
    for rel in ("log/x.txt", "build/o", "install/i", "pkg/__pycache__/a.pyc", "pkg/b.pyc"):  # explicit excludes
        (repo / rel).parent.mkdir(parents=True, exist_ok=True)
        (repo / rel).write_text("gen\n")
    assert digest.code_digest({"proj": repo}) == d1
    (repo / "pkg" / "out.gen").write_text("1\n")
    assert digest.code_digest({"proj": repo}, generated=["pkg/*.gen"]) == d1  # adapter-declared generated
    (repo / "pkg" / "out.gen").unlink()
    exp = digest.export_repo(repo)
    assert exp.name == "proj" and (exp / "pkg" / "log" / "hidden.py").is_file() and not (exp / "build").exists()
    assert digest.code_digest({"proj": exp}) == d1  # what is built from the export is what was digested
    assert digest.export_repo(repo) == exp  # cached by content


def test_proc_files_and_stamps(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOLOOP_SCRATCH", str(tmp_path / "scratch"))
    wrapper = tmp_path / "wrap.sh"
    wrapper.write_text("exec app\n")
    repo = git_repo(tmp_path / "proj", {"x": "1\n"})
    procs = [{"name": "app", "cmd": ["bash", str(wrapper), f"cfg:={repo}/x", "--ros-args"], "env": {}},
             {"name": "b", "cmd": ["bash", "-c", f"source {wrapper} && exec x"], "env": {}}]
    files = digest.proc_files(procs, [repo])
    assert list(files) == [str(wrapper)]
    w0 = digest.workspace_digest({"proj": repo}, procs, {}, files)
    wrapper.write_text("exec app --cheat\n")
    assert digest.workspace_digest({"proj": repo}, procs, {}, digest.proc_files(procs, [repo])) != w0
    repos = {"proj": repo}
    assert digest.read_stamp("a", repos) is None
    digest.write_stamp("a", repos, "abc", "run1")
    assert digest.read_stamp("a", repos)["code_digest"] == "abc" and digest.read_stamp("b", repos) is None
    digest.clear_stamp("a", repos)
    assert digest.read_stamp("a", repos) is None


def test_evaluator_digest_pinned_per_process(tmp_path):
    adir = tmp_path / "adapters" / "x"
    adir.mkdir(parents=True)
    (adir / "adapter.py").write_text("ADAPTER = 1\n")
    pinned = digest.evaluator_digest(adir)
    assert digest.evaluator_drift(adir) is None
    (adir / "adapter.py").write_text("ADAPTER = 2  # edited mid-command\n")
    assert digest.evaluator_digest(adir) == pinned  # records what was loaded, not what is on disk now
    assert digest.evaluator_digest_on_disk(adir) != pinned and "changed on disk" in digest.evaluator_drift(adir)


def test_export_same_content_different_names(tmp_path, monkeypatch):
    """Regression: two worktrees with identical content but different dir names (consecutive mutate runs)
    must each get an existing export, never a path that was cached under the other name."""
    monkeypatch.setenv("ROBOLOOP_SCRATCH", str(tmp_path / "scratch"))
    a = git_repo(tmp_path / "wt-1", {"pkg/package.xml": "<p/>\n"})
    b = git_repo(tmp_path / "wt-2", {"pkg/package.xml": "<p/>\n"})
    ea, eb = digest.export_repo(a), digest.export_repo(b)
    assert ea.is_dir() and eb.is_dir() and (eb / "pkg" / "package.xml").is_file()
    assert digest.code_digest({"r": ea}) == digest.code_digest({"r": eb}) == digest.code_digest({"r": a})
    import pytest
    with pytest.raises(FileNotFoundError):
        digest.digest_files(tmp_path / "missing")
