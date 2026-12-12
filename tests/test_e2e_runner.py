"""End to end: the fake adapter (an rclpy talker as the app) through the real runner and CLI."""
import json
import os
import subprocess
from pathlib import Path

import pytest
from conftest import git_repo, needs_ros

from roboloop.core import cli
from roboloop.core.bag import BagEpisode
from roboloop.core import isolate
from roboloop.core.runner import parse_range, processes_with_token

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
    mp.setenv("ROBOLOOP_DOMAIN_RANGE", os.environ.get("ROBOLOOP_DOMAIN_RANGE", "10-19"))
    yield {"repo": repo, "runs": base / "runs"}
    mp.undo()


def last_run(env, scenario):
    return sorted(env["runs"].glob(f"*-fake-{scenario}-*"))[-1]


def alive_cmdlines(needle: str, token: str) -> list[str]:
    """Live processes of THIS episode (by its env token) running `needle`. Not host-wide: a concurrent
    test session's escapee is alive during its own episode."""
    out = []
    for entry in Path("/proc").iterdir():
        if entry.name.isdigit():
            try:
                cmd = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode()
                env_ = (entry / "environ").read_bytes().split(b"\0")
            except OSError:
                continue
            if cmd.strip() == needle and f"ROBOLOOP_EPISODE={token}".encode() in env_:
                out.append(cmd)
    return out


def assert_clean(meta):
    assert processes_with_token(meta["token"]) == []
    with pytest.raises(ProcessLookupError):
        os.killpg(meta["pgid"], 0)  # the episode's process group is gone
    assert meta["group_stop"] in ("none", "SIGINT", "SIGTERM", "SIGKILL")
    assert alive_cmdlines("sleep 1001", meta["token"]) == []  # the setsid escapee did not survive (pid ns / cgroup / sweep)
    if isolate.cgroup_unavailable() is None:
        assert meta["cgroup_empty"]
    if isolate.userns_unavailable() is not None:
        assert any("sleep 1001" in s for s in meta["swept"])  # fallback: found by the env token


def run(env, scenario, *extra):
    code = cli.main(["run", "--adapter", "fake", "--scenario", scenario, "--note", f"e2e {scenario}", *extra])
    run_dir = last_run(env, scenario)
    return code, run_dir, json.loads((run_dir / "episode.json").read_text())


def test_ok_records_and_passes(env):
    code, run_dir, meta = run(env, "ok")
    assert (code, meta["outcome"]) == (0, "pass"), (run_dir / "report.txt").read_text()
    ep = BagEpisode(run_dir)
    values = [m.data for _, _, m in ep.messages(["/counter"])]
    assert len(values) > 20 and values == sorted(values)
    assert meta["domain_id"] in parse_range(os.environ["ROBOLOOP_DOMAIN_RANGE"]) and meta["procs"][0]["exit_code"] == 0
    assert (run_dir / "logs" / "app.log").exists() and len((run_dir / "report.txt").read_text().splitlines()) <= 40
    assert_clean(meta)
    # ROS writes stay inside the run dir
    assert any((run_dir / "logs" / "ros").iterdir())
    assert meta["built"] is False  # the fake adapter has nothing to build
    priv = meta["procs"][1]
    assert priv["privileged"] and priv["liveness"]["alive"] and not priv["liveness"]["stopped"]
    app_log = (run_dir / "logs" / "app.log").read_text()
    if isolate.userns_unavailable() is None:
        assert meta["procs"][0]["sandboxed"]
        assert "ledger_visible=False ledger_writable=False" in app_log, app_log[:500]
        pids = int(app_log.split("pids=")[1].split()[0])
        assert pids < 20  # sees only its own namespace
        leaks = app_log.split("LEAKS ")[1].splitlines()[0]
        assert "run_name_seen=[]" in leaks, leaks  # no env value, path, fd or mount names the run/scenario
        assert "dot_ros=-1" in leaks and "scratch_entries=0" in leaks and "tmpdir_ok=True" in leaks, leaks
        assert int(leaks.split("tmp_entries=")[1].split()[0]) <= 1, leaks  # private /tmp
    assert (run_dir / "work").is_dir() and not (run_dir / "work").is_symlink()
    assert not any((env["runs"] / ".areas").iterdir())  # the opaque area was moved into the run dir
    assert meta["leaks"] == []  # teardown scan: no file the sandbox could read names the run or scenario
    assert (run_dir / "bag").is_dir() and meta["bag"].startswith("bag/")  # recorded in the area, moved in
    rec = (run_dir / "logs" / "recorder.log").read_text()
    assert ".areas" in rec and run_dir.name not in rec  # even the recorder's bag path names no run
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


def test_privileged_proc_stopped_fails(env):
    code, run_dir, meta = run(env, "priv_stop")
    assert (code, meta["outcome"]) == (1, "check_failed:privileged_procs"), (run_dir / "report.txt").read_text()
    assert meta["procs"][1]["liveness"]["stopped"]
    assert_clean(meta)


def test_ready_probe_one_at_a_time_with_remaining_time(env):
    code, run_dir, meta = run(env, "probe")
    assert meta["outcome"] == "pass", (run_dir / "report.txt").read_text()
    events = [line.split() for line in (run_dir / "work" / "probe.log").read_text().splitlines()]
    assert [e[0] for e in events] == ["start", "end"] * 3  # never overlapping, stopped once it passed
    assert all(float(e[2]) > 0 for e in events if e[0] == "start")


def test_no_build_refuses_stale_install(env, capsys):
    assert run(env, "ok")[0] == 0  # builds, stamps
    code, run_dir, meta = run(env, "ok", "--no-build")
    assert code == 0 and meta["built"] == "stamped"
    extra = env["repo"] / "ignored_helper.py"
    extra.write_text("x = 1\n")
    try:
        code, run_dir, meta = run(env, "ok", "--no-build")
        assert (code, meta["outcome"]) == (2, "infra_error") and "--no-build" in meta["infra_error"]
    finally:
        extra.unlink()


def test_heldout_is_refused_by_run_and_aggregated_by_verify(env, capsys):
    assert cli.main(["run", "--adapter", "fake", "--scenario", "secret_hold"]) == 2
    rows_before = (env["runs"] / "ledger.jsonl").read_text().count("\n")
    assert cli.main(["verify", "--adapter", "fake", "--heldout", "--n", "1"]) == 0
    out = capsys.readouterr().out
    assert "1/1 scenarios pass" in out and "secret" not in out and "98765" not in out
    lines = (env["runs"] / "ledger.jsonl").read_text().splitlines()
    assert len(lines) == rows_before + 1  # aggregate row only
    row = json.loads(lines[-1])
    assert row["split"] == "heldout" and row["outcome"] == "1/1" and "secret" not in lines[-1]
    run_dir = sorted(env["runs"].glob("*-fake-heldout-*"))[-1]
    assert (run_dir.stat().st_mode & 0o077) == 0
    for name in ("episode.json", "report.json", "report.txt"):
        text = (run_dir / name).read_text()
        assert "98765" not in text and "secret_hold" not in text and "4242" not in text, name
    assert cli.main(["rescore", str(run_dir), "--dry-run"]) == 0  # resolved from the held-out set by hash
    assert cli.main(["ledger", "--check"]) == 0


def test_fallback_without_isolation_still_kills_escapee(env, monkeypatch):
    monkeypatch.setenv("ROBOLOOP_ISOLATION", "none")
    code, run_dir, meta = run(env, "ok")
    assert code == 0 and meta["isolation"]["warnings"]
    assert any("sleep 1001" in s for s in meta["swept"]) and alive_cmdlines("sleep 1001", meta["token"]) == []


def test_no_state_survives_between_episodes(env):
    """The app writes to $HOME, /var/tmp and /dev/shm; the next episode must see none of it (no
    cross-episode memory, e.g. counting episodes to guess which ones inject a fault)."""
    if isolate.userns_unavailable() is not None:
        pytest.skip("needs namespace isolation")
    marks = [Path.home() / ".roboloop_e2e_persist", Path("/var/tmp/roboloop_e2e_persist"),
             Path("/dev/shm/roboloop_e2e_persist")]
    logs = []
    for _ in range(2):
        code, run_dir, meta = run(env, "persist")
        assert code == 0, (run_dir / "report.txt").read_text()
        logs.append((run_dir / "logs" / "app.log").read_text().split("PERSIST ")[1].splitlines()[0])
        assert not any(m.exists() for m in marks)  # nothing left on the host
    assert logs[1].startswith("seen=[]"), logs
    assert ".roboloop_e2e_persist" not in logs[0].split("wrote=")[1].split("/var")[0]  # $HOME read-only
    assert "/dev/shm/roboloop_e2e_persist" in logs[0]  # /dev/shm writable (DDS) but cleaned at teardown
