"""Episode runner: lease a ROS domain, record, launch, supervise, tear down, sweep.

Process model: a holder process leads one process group that every ProcSpec and the live monitor
join, so one killpg reaches the whole graph even after procs[0] exits. The bag recorder has its own
group so it can be stopped cleanly (SIGINT) before the graph is killed. When available (isolate.py),
every process also runs in a systemd user scope under the episode's slice, which teardown kills as a
whole and checks empty, and non-privileged procs run in a user+PID+mount namespace. Every process
carries ROBOLOOP_EPISODE=<token> in its environment; the final sweep kills anything that still carries
the token (fallback for hosts without cgroup isolation). Lifecycle shape follows rah's run_episode
(Apache-2.0, see LICENSES.md), re-written for out-of-process ROS graphs.
"""
from __future__ import annotations

import contextlib
import fcntl
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import uuid
from dataclasses import asdict
from pathlib import Path

from . import isolate
from .adapter_api import LaunchSpec

DEFAULT_DOMAIN_RANGE = "100-139"


class InfraError(Exception):
    """Roboloop or the host failed; never a robot verdict."""


def parse_range(text: str) -> range:
    lo, _, hi = text.partition("-")
    lo_i, hi_i = int(lo), int(hi or lo)
    if not 0 <= lo_i <= hi_i <= 232:
        raise InfraError(f"bad ROBOLOOP_DOMAIN_RANGE {text!r}")
    return range(lo_i, hi_i + 1)


def lease_dir() -> Path:
    """Host-wide (per user) lease dir: every roboloop process on this host, whatever its runs dir, must
    see the same leases, or two of them share a ROS domain and their DDS traffic mixes."""
    base = os.environ.get("ROBOLOOP_LEASE_DIR")
    if base:
        return Path(base)
    runtime = os.environ.get("XDG_RUNTIME_DIR")
    if runtime and os.path.isdir(runtime):
        return Path(runtime) / "roboloop" / "leases"
    return Path(tempfile.gettempdir()) / f"roboloop-leases-{os.getuid()}"


@contextlib.contextmanager
def lease_domain(runs_dir: Path, domain_range: str | None = None):
    """Hold an flock on <lease_dir>/<id>.lock for the episode; the kernel frees it if we die."""
    ids = parse_range(domain_range or os.environ.get("ROBOLOOP_DOMAIN_RANGE", DEFAULT_DOMAIN_RANGE))
    lease_dir_ = lease_dir()
    lease_dir_.mkdir(parents=True, exist_ok=True)
    for domain in ids:
        fd = os.open(lease_dir_ / f"{domain}.lock", os.O_RDWR | os.O_CREAT, 0o644)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            os.close(fd)
            continue
        try:
            os.ftruncate(fd, 0)
            os.write(fd, f"{os.getpid()}\n".encode())
            yield domain
        finally:
            os.close(fd)
        return
    raise InfraError(f"no free ROS_DOMAIN_ID in {ids.start}-{ids.stop - 1}")


def pick_rmw() -> str | None:
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if prefix and (Path(prefix) / "share" / "rmw_cyclonedds_cpp").is_dir():
            return "rmw_cyclonedds_cpp"
    return None


def episode_env(domain: int, token: str, area: Path | None = None) -> dict[str, str]:
    if not os.environ.get("ROS_DISTRO"):
        raise InfraError("ROS environment not sourced (source /opt/ros/<distro>/setup.bash)")
    env = dict(os.environ)
    env.update(ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               ROBOLOOP_EPISODE=token, PYTHONUNBUFFERED="1")
    if area is not None:  # ROS logs, ROS home, launch's temp params files: the area's non-exposed core/ dirs
        env.update(isolate.area_env(area, sandboxed=False))
    env.pop("ROS_LOCALHOST_ONLY", None)
    env.pop("ROS_STATIC_PEERS", None)
    rmw = pick_rmw()
    if rmw:
        env["RMW_IMPLEMENTATION"] = rmw
    return env


def processes_with_token(token: str) -> list[int]:
    needle = f"ROBOLOOP_EPISODE={token}".encode()
    found = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit() or int(entry.name) == os.getpid():
            continue
        try:
            if needle in (entry / "environ").read_bytes().split(b"\0"):
                found.append(int(entry.name))
        except OSError:
            continue
    return found


def proc_name(pid: int) -> str:
    try:
        return Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()[:200]
    except OSError:
        return "?"


def _group_alive(pgid: int, children: list[subprocess.Popen]) -> bool:
    for child in children:
        child.poll()  # reap our own zombies so they don't count as members
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def stop_group(pgid: int, children: list[subprocess.Popen], grace=(5.0, 3.0)) -> str:
    """SIGINT -> SIGTERM -> SIGKILL a process group; return the signal that finished it."""
    for sig, wait_s in ((signal.SIGINT, grace[0]), (signal.SIGTERM, grace[1]), (signal.SIGKILL, 2.0)):
        if not _group_alive(pgid, children):
            return "none" if sig == signal.SIGINT else signal.Signals(sig).name
        with contextlib.suppress(ProcessLookupError):
            os.killpg(pgid, sig)
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline and _group_alive(pgid, children):
            time.sleep(0.05)
    return "SIGKILL"


def sweep(token: str) -> list[str]:
    """Kill every leftover process carrying this episode's token."""
    leftovers = processes_with_token(token)
    if not leftovers:
        return []
    names = [f"{pid} {proc_name(pid)}" for pid in leftovers]
    for sig in (signal.SIGTERM, signal.SIGKILL):
        for pid in processes_with_token(token):
            with contextlib.suppress(ProcessLookupError, PermissionError):
                os.kill(pid, sig)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and processes_with_token(token):
            time.sleep(0.05)
    still = processes_with_token(token)
    if still:
        raise InfraError(f"could not kill leftover processes: {still}")
    return names


def _wait_for_text(path: Path, text: str, timeout_s: float, proc: subprocess.Popen) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            return False
        if path.exists() and text in path.read_text(errors="replace"):
            return True
        time.sleep(0.05)
    return False


def recorder_subscribed(rec_log: Path, topics: list[str]) -> bool:
    if not topics:
        return True
    text = rec_log.read_text(errors="replace") if rec_log.exists() else ""
    return all(f"Subscribed to topic '{t}'" in text for t in topics)


def run_episode(spec: LaunchSpec, run_dir: Path, runs_dir: Path, domain_range: str | None = None,
                area: Path | None = None, ro_paths=(), secrets=()) -> dict:
    """Run one episode and return the runner part of episode.json. Raises InfraError on host failure.

    area: the episode's opaque dir (isolate.new_area; prepare() got <area>/work). App-visible paths and env
    live there so they carry no run name; it is moved into run_dir at the end. ro_paths: extra paths
    (repos, installs) sandboxed procs may read even if under a masked host dir. secrets: strings (run name,
    scenario id, seed) that must not appear in files the sandbox could read; hits -> meta["leaks"] + warning."""
    from .digest import ROOT
    logs = run_dir / "logs"
    logs.mkdir(parents=True, exist_ok=True)
    area = Path(area) if area is not None else isolate.new_area(runs_dir)
    token = uuid.uuid4().hex[:16]
    record_topics = list(dict.fromkeys(
        list(spec.record_topics) + ([spec.progress_topic] if spec.progress_topic else []) + list(spec.action_status_topics)))
    meta: dict = {"token": token, "launch": asdict(spec), "ready": False, "timed_out": False, "stalled": False,
                  "done_reason": None, "timings": {}, "procs": [], "swept": [], "isolation": isolate.summary()}
    meta["launch"]["procs"] = [{**p, "cwd": str(p["cwd"]) if p["cwd"] else None} for p in meta["launch"]["procs"]]
    meta["launch"]["record_topics"] = record_topics
    use_scope = isolate.cgroup_unavailable() is None
    use_ns = isolate.userns_unavailable() is None
    opened: list = []
    children: list[subprocess.Popen] = []
    holder = recorder = monitor = probe = None
    procs: list[subprocess.Popen] = []
    members: list[isolate.Members] = []
    exit_t: dict[int, float] = {}
    start = time.monotonic()
    wall_start = time.time()
    rel = lambda: round(time.monotonic() - start, 3)  # noqa: E731

    def log_file(name: str, mode: str = "wb", base: Path = logs):
        handle = open(base / f"{name}.log", mode)
        opened.append(handle)
        return handle

    masks = [p for p, _ in isolate.masked_roots(runs_dir, ROOT)]

    def wrap(cmd: list[str], index: int, name: str, sandbox: bool = False, proc=None) -> list[str]:
        prefix = isolate.scope_prefix(token, index, name) if use_scope else []
        if sandbox and use_ns:
            ro = [*ro_paths, *(getattr(spec, "ro_paths", None) or []), *(getattr(proc, "ro_paths", None) or [])]
            ro += isolate.referenced_paths([list(cmd), list((getattr(proc, "env", None) or {}).values())], masks)
            prefix += isolate.sandbox_prefix(area, runs_dir, ROOT, ro)
        return prefix + list(cmd)

    def kill_probe() -> None:
        if probe is not None and probe.poll() is None:
            with contextlib.suppress(ProcessLookupError):
                probe.kill()
            probe.wait()

    with lease_domain(runs_dir, domain_range) as domain:
        env = episode_env(domain, token, area)
        meta.update(domain_id=domain, rmw=env.get("RMW_IMPLEMENTATION", "default"))
        try:
            holder = subprocess.Popen(wrap(["sleep", "infinity"], 0, "holder"), process_group=0, env=env,
                                      stdin=subprocess.DEVNULL)
            children.append(holder)
            pgid = holder.pid
            meta["pgid"] = pgid
            if not record_topics:
                raise InfraError("LaunchSpec.record_topics is empty")
            rec_cmd = ["ros2", "bag", "record", "-s", "mcap", "-o", str(area / "bag"), "--include-hidden-topics",
                       "--disable-keyboard-controls", "--topics", *record_topics]
            rec_log = logs / "recorder.log"
            recorder = subprocess.Popen(wrap(rec_cmd, 1, "recorder"), process_group=0, env=env,
                                        stdin=subprocess.DEVNULL, stdout=log_file("recorder"), stderr=subprocess.STDOUT)
            children.append(recorder)
            if not _wait_for_text(rec_log, "Recording", 30.0, recorder):
                raise InfraError(f"bag recorder did not start (see {rec_log})")
            start = time.monotonic()
            meta["start_ns"] = time.time_ns()

            for i, p in enumerate(spec.procs):
                try:
                    sandboxed = use_ns and not p.privileged
                    proc = subprocess.Popen(wrap(p.cmd, 10 + i, p.name, sandbox=not p.privileged, proc=p), cwd=p.cwd,
                                            env={**env, **(isolate.area_env(area, True) if sandboxed else {}), **p.env},
                                            process_group=pgid, stdin=subprocess.DEVNULL,
                                            # a sandboxed proc's log fd path must not name the run dir either
                                            stdout=log_file(p.name, base=area / "logs" if sandboxed else logs),
                                            stderr=subprocess.STDOUT)
                except OSError as error:
                    raise InfraError(f"cannot start {p.name}: {error}") from error
                procs.append(proc)
                children.append(proc)
                members.append(isolate.Members(proc.pid, token))
            mon_cmd = [sys.executable, "-m", "roboloop.core.monitor", "--stall", str(spec.stall_s),
                       "--ready", *spec.ready.topics]
            if spec.progress_topic:
                mon_cmd += ["--progress", spec.progress_topic]
            if spec.progress_field:
                mon_cmd += ["--field", spec.progress_field]
            monitor = subprocess.Popen(wrap(mon_cmd, 2, "monitor"), env=env, process_group=pgid,
                                       stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=log_file("monitor"))
            children.append(monitor)
            os.set_blocking(monitor.stdout.fileno(), False)

            app = procs[0] if procs else None
            # Ready also means the recorder has subscribed to every recorded ready/progress topic; under
            # load its discovery can lag the monitor's by seconds and the start of the episode is lost.
            must_record = [t for t in [*spec.ready.topics, spec.progress_topic] if t and t in record_topics]
            topics_ready = False
            ready_deadline = time.monotonic() + spec.ready.timeout_s
            run_deadline = None
            probe_next, probe_backoff, last_sample = 0.0, 0.2, 0.0
            buffer = ""
            while True:
                time.sleep(0.05)
                now = time.monotonic()
                for i, proc in enumerate(procs):
                    if i not in exit_t and proc.poll() is not None:
                        exit_t[i] = rel()
                if now - last_sample >= 1.0:
                    last_sample = now
                    for m in members:
                        m.sample(rel())
                try:
                    buffer += os.read(monitor.stdout.fileno(), 65536).decode(errors="replace")
                except BlockingIOError:
                    pass
                events = []
                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)
                    with contextlib.suppress(json.JSONDecodeError):
                        events.append(json.loads(line))
                if monitor.poll() is not None and not meta["done_reason"]:
                    raise InfraError(f"monitor exited with {monitor.returncode} (see logs/monitor.log)")
                if any(e.get("event") == "ready" for e in events):
                    topics_ready = True
                if not meta["ready"]:
                    if app is not None and app.poll() is not None:
                        meta["done_reason"] = "app_exit_before_ready"
                        break
                    probe_ok = False
                    if topics_ready and recorder_subscribed(rec_log, must_record):
                        if spec.ready.cmd is None:
                            probe_ok = True
                        else:
                            # One probe at a time, with backoff; it gets the time left and may block internally.
                            if probe is not None and probe.poll() is not None:
                                probe_ok = probe.returncode == 0
                                probe = None
                                if not probe_ok:
                                    probe_next = now + probe_backoff
                                    probe_backoff = min(probe_backoff * 2, 2.0)
                            if not probe_ok and probe is None and now >= probe_next:
                                remaining = max(ready_deadline - now, 0.0)
                                probe = subprocess.Popen(
                                    spec.ready.cmd, env={**env, "ROBOLOOP_READY_REMAINING_S": f"{remaining:.1f}"},
                                    process_group=pgid, stdin=subprocess.DEVNULL,
                                    stdout=log_file("ready_probe", "ab"), stderr=subprocess.STDOUT)
                                children.append(probe)
                    if probe_ok:
                        meta["ready"] = True
                        meta["timings"]["t_ready"] = rel()
                        run_deadline = time.monotonic() + spec.timeout_s
                        for m in members:
                            m.sample(rel(), ready=True)
                    elif time.monotonic() > ready_deadline:
                        meta["done_reason"] = "ready_timeout"
                        kill_probe()
                        break
                    continue
                stall = next((e for e in events if e.get("event") == "stall"), None)
                if stall:
                    meta["stalled"] = True
                    meta["stall"] = {"t": rel(), "idle_s": stall.get("idle_s")}
                    meta["done_reason"] = "stalled"
                    break
                if spec.done_when == "app_exit" and app is not None and app.poll() is not None:
                    meta["done_reason"] = "app_exit"
                    meta["timings"]["t_app_exit"] = exit_t.get(0, rel())
                    time.sleep(spec.settle_s)
                    break
                if time.monotonic() > run_deadline:
                    meta["timed_out"] = spec.done_when == "app_exit"
                    meta["done_reason"] = "timeout"
                    break
            meta["timings"]["t_end"] = rel()
        finally:
            kill_probe()
            pre_codes = [proc.poll() for proc in procs]
            # 0. liveness of every proc and its members just before teardown (stopped / dead / vanished)
            t_td = rel()
            for i, proc in enumerate(procs):
                if i not in exit_t and pre_codes[i] is not None:
                    exit_t[i] = t_td
            reports = []
            for i, proc in enumerate(procs):
                try:
                    reports.append(members[i].report(t_td, pre_codes[i] is None))
                except Exception as error:  # noqa: BLE001 - recorded, judged by the privileged_procs check
                    reports.append({"alive": pre_codes[i] is None, "error": f"{type(error).__name__}: {error}"})
            # 1. stop the recorder cleanly so the MCAP gets its summary
            if recorder is not None:
                meta["recorder_stop"] = stop_group(recorder.pid, [recorder], grace=(15.0, 5.0))
                meta["recorder_exit"] = recorder.returncode
            # 2. take down the graph, 3. kill what is left in the episode's cgroup, 4. sweep token carriers
            if holder is not None:
                meta["group_stop"] = stop_group(holder.pid, children)
            for i, (p, proc, pre) in enumerate(zip(spec.procs, procs, pre_codes)):
                meta["procs"].append({"name": p.name, "privileged": p.privileged, "exit_code": proc.poll(),
                                      "exited_self": pre is not None, "t_exit": exit_t.get(i),
                                      "sandboxed": use_ns and not p.privileged, "liveness": reports[i]})
            for handle in opened:
                handle.close()
            if monitor is not None and monitor.stdout:
                monitor.stdout.close()
            if use_scope:
                killed, still = isolate.kill_slice(token)
                meta["swept"] += killed
                meta["cgroup_empty"] = not still
                if still:
                    raise InfraError(f"processes survived the episode cgroup kill: {still}")
            meta["swept"] += sweep(token)
            if use_ns and any(not p.privileged for p in spec.procs):
                meta["shm_removed"] = isolate.clean_shm(wall_start)
            leaks = isolate.scan_exposed(area, [run_dir.name, *secrets])
            meta["leaks"] = leaks
            if leaks:
                files = sorted({h.rsplit(": ", 1)[0] for h in leaks})
                meta["isolation"]["warnings"].append(f"{len(files)} file(s) readable by the sandbox name the run "
                                                     f"or scenario: {', '.join(files[:3])}")
            try:
                isolate.collect_area(area, run_dir)
            except Exception as error:  # noqa: BLE001 - keep the area for inspection, episode is infra_error
                meta["area"] = str(area)
                raise InfraError(f"collecting the episode area {area} failed: {type(error).__name__}: {error}") from error
    bags = sorted((run_dir / "bag").glob("*.mcap"))
    if not bags:
        raise InfraError(f"no MCAP written (see {logs / 'recorder.log'})")
    meta["bag"] = str(bags[0].relative_to(run_dir))
    return meta
