"""Sandbox helpers: opaque episode area and the read-only exposure of masked host paths."""
from pathlib import Path

from roboloop.core import isolate


def test_area_is_opaque_and_collected(tmp_path):
    runs = tmp_path / "runs"
    run_dir = runs / "20260101-000000-adapter-secret_scenario-1"
    (run_dir / "logs").mkdir(parents=True)
    area = isolate.new_area(runs)
    assert "secret" not in str(area) and area.parent == runs / ".areas" and (area.stat().st_mode & 0o077) == 0
    (run_dir / "work").symlink_to(area / "work")
    (area / "work" / "private").mkdir()
    (area / "work" / "private" / "scene.xml").write_text("s")
    (area / "ros_log" / "x.log").write_text("l")
    (area / "logs" / "app.log").write_text("a")
    isolate.collect_area(area, run_dir)
    assert (run_dir / "work" / "private" / "scene.xml").read_text() == "s" and not (run_dir / "work").is_symlink()
    assert (run_dir / "logs" / "ros" / "x.log").is_file() and (run_dir / "logs" / "app.log").is_file()
    assert not area.exists()
    isolate.collect_area(area, run_dir)  # idempotent


def test_referenced_paths_expose_installs_only(tmp_path):
    mask = tmp_path / "scratch"
    inst = mask / "inst-abc" / "install"
    (inst / "share").mkdir(parents=True)
    (inst / "setup.bash").write_text("")
    (inst / "share" / "app.yaml").write_text("")
    (mask / "other_run_notes.txt").write_text("")
    cmds = [["bash", "-c", f"source /opt/x/setup.bash && source {inst}/setup.bash && exec app"],
            ["run.sh", str(inst), f"--params-file={inst}/share/app.yaml", "-p", "x:=1"]]
    found = set(isolate.referenced_paths(cmds, [mask.resolve()]))
    assert found == {inst.resolve(), (inst / "share" / "app.yaml").resolve()}  # never the mask root or siblings


def test_sandbox_script_never_names_the_run_dir(tmp_path):
    runs = tmp_path / "runs"
    area = isolate.new_area(runs)
    argv = isolate.sandbox_prefix(area, runs, Path(__file__).resolve().parents[1], [tmp_path / "repo"])
    assert "scenario" not in " ".join(argv) and str(area) in argv[argv.index("-c") + 1]


def test_scan_exposed_and_env_split(tmp_path):
    area = isolate.new_area(tmp_path / "runs")
    run = "20260101-000000-adapter-obstacle_on_goal-1"
    (area / "ros_log" / "rec.log").write_text(f"Starting recording to '/runs/{run}/bag'")
    (area / "work" / "private" ).mkdir()
    (area / "work" / "private" / "world.json").write_text("obstacle_on_goal")   # hidden from the app: fine
    (area / "core" / "ros_log" / "sim.log").write_text("obstacle_on_goal")      # not exposed: fine
    (area / "tmp" / "ok.txt").write_text("nothing here")
    hits = isolate.scan_exposed(area, [run, "obstacle_on_goal", ""])
    assert hits == [f"ros_log/rec.log: {run}", "ros_log/rec.log: obstacle_on_goal"]
    assert isolate.area_env(area, True)["ROS_LOG_DIR"] == str(area / "ros_log")
    assert isolate.area_env(area, False)["ROS_LOG_DIR"] == str(area / "core" / "ros_log")
    assert all(not v.startswith(str(area / s)) for v in isolate.area_env(area, False).values() for s in isolate.EXPOSED)


def test_domain_leases_are_host_wide_across_runs_dirs(tmp_path, monkeypatch):
    """Two roboloop processes with different runs dirs must not get the same ROS domain (DDS cross-talk
    between concurrent sessions made e2e verdicts flaky)."""
    import pytest
    from roboloop.core.runner import InfraError, lease_domain
    monkeypatch.setenv("ROBOLOOP_LEASE_DIR", str(tmp_path / "leases"))
    with lease_domain(tmp_path / "runsA", "7-7") as a:
        assert a == 7
        with pytest.raises(InfraError):
            with lease_domain(tmp_path / "runsB", "7-7"):
                pass
        with lease_domain(tmp_path / "runsB", "7-8") as b:
            assert b == 8


def test_collect_area_merges_colliding_latest_symlinks(tmp_path):
    """Both the app's and a privileged proc's `ros2 launch` write ros_log/latest: merging must not crash."""
    run_dir = tmp_path / "runs" / "r1"
    (run_dir / "logs").mkdir(parents=True)
    area = isolate.new_area(tmp_path / "runs")
    for base in (area / "ros_log", area / "core" / "ros_log"):
        d = base / f"2026-launch-{base.parent.name}"
        d.mkdir()
        (d / "launch.log").write_text(str(base))
        (base / "latest").symlink_to(d.name)
        (base / "python3_1.log").write_text(str(base))  # same file name in both
    isolate.collect_area(area, run_dir)
    ros = run_dir / "logs" / "ros"
    assert (ros / "latest").is_symlink() and (ros / "latest.1").is_symlink()
    assert (ros / "python3_1.log").is_file() and (ros / "python3_1.log.1").is_file()
    assert len(list(ros.glob("2026-launch-*"))) == 2 and not area.exists()
