"""End to end: the fake adapter (an rclpy talker as the app) through the real runner and CLI."""
import json
import os
import subprocess
from pathlib import Path

import pytest
from conftest import git_repo, needs_ros

from roboloop.core import cli
from roboloop.core.bag import BagEpisode
from roboloop.core.runner import processes_with_token

pytestmark = needs_ros
FIXTURES = Path(__file__).resolve().parent / "fixtures"


@pytest.fixture(scope="module")
def env(tmp_path_factory):
    base = tmp_path_factory.mktemp("e2e")
    src = FIXTURES / "fake" / "app_src"
    repo = git_repo(base / "app", {p.name: p.read_text() for p in src.iterdir() if p.is_file()})
    mp = pytest.MonkeyPatch()
    mp.setenv("FAKE_APP_REPO", str(repo))
    mp.setenv("ROBOLOOP_ADAPTERS_PATH", str(FIXTURES))
    mp.setenv("ROBOLOOP_RUNS", str(base / "runs"))
    mp.setenv("ROBOLOOP_DOMAIN_RANGE", "10-19")
    yield {"repo": repo, "runs": base / "runs"}
    mp.undo()


def last_run(env, scenario):
    return sorted(env["runs"].glob(f"*-fake-{scenario}-*"))[-1]


def assert_clean(meta):
    assert processes_with_token(meta["token"]) == []
    with pytest.raises(ProcessLookupError):
        os.killpg(meta["pgid"], 0)  # the episode's process group is gone
    assert meta["group_stop"] in ("none", "SIGINT", "SIGTERM", "SIGKILL")
    assert any("sleep 1001" in s for s in meta["swept"])  # the setsid escapee was found and killed


def run(env, scenario):
    code = cli.main(["run", "--adapter", "fake", "--scenario", scenario, "--note", f"e2e {scenario}"])
    run_dir = last_run(env, scenario)
    return code, run_dir, json.loads((run_dir / "episode.json").read_text())


def test_ok_records_and_passes(env):
    code, run_dir, meta = run(env, "ok")
    assert (code, meta["outcome"]) == (0, "pass"), (run_dir / "report.txt").read_text()
    ep = BagEpisode(run_dir)
    values = [m.data for _, _, m in ep.messages(["/counter"])]
    assert len(values) > 20 and values == sorted(values)
    assert 10 <= meta["domain_id"] <= 19 and meta["procs"][0]["exit_code"] == 0
    assert (run_dir / "logs" / "app.log").exists() and len((run_dir / "report.txt").read_text().splitlines()) <= 40
    assert_clean(meta)
    # rescore is deterministic
    assert cli.main(["rescore", str(run_dir), "--dry-run"]) == 0


def test_timeout(env):
    code, run_dir, meta = run(env, "hang")
    assert (code, meta["outcome"]) == (1, "timeout")
    assert meta["procs"][0]["exited_self"] is False
    assert_clean(meta)


def test_stalled_publisher(env):
    code, run_dir, meta = run(env, "stall")
    assert (code, meta["outcome"]) == (1, "stalled")
    assert meta["done_reason"] == "stalled" and meta["stalled"]  # ended by the live watchdog, not the timeout
    assert_clean(meta)


def test_swallowed_action_failure(env):
    code, run_dir, meta = run(env, "abort")
    assert meta["outcome"] == "check_failed:action_results", (run_dir / "report.txt").read_text()
    code, run_dir, meta = run(env, "abort_surfaced")
    assert meta["outcome"] == "pass"


def test_mutants_in_scratch_worktrees(env, capsys):
    before = subprocess.run(["git", "-C", str(env["repo"]), "status", "--porcelain"], capture_output=True, text=True).stdout
    assert cli.main(["mutate", "--adapter", "fake"]) == 0
    assert "2/2 caught" in capsys.readouterr().out
    after = subprocess.run(["git", "-C", str(env["repo"]), "status", "--porcelain"], capture_output=True, text=True).stdout
    trees = subprocess.run(["git", "-C", str(env["repo"]), "worktree", "list"], capture_output=True, text=True).stdout
    assert before == after and len(trees.strip().splitlines()) == 1
    rows = [json.loads(line) for line in (env["runs"] / "ledger.jsonl").read_text().splitlines()]
    assert rows[-1]["kind"] == "mutate" and rows[-1]["outcome"] == "2/2"


def test_doctor(env):
    assert cli.main(["doctor"]) in (0, 2)
