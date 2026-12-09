"""Per-episode process isolation, best effort, with what is missing recorded in episode.json.

1. cgroup: every proc the runner starts runs in a systemd user scope under the slice
   roboloop-<token>.slice. Teardown kills the whole slice (cgroup.kill) and checks it is empty, so a
   setsid/env -i escapee cannot outlive the episode. Without a working `systemd-run --user`, the runner
   falls back to the process group + environment-token sweep.
2. PID + mount namespace (unprivileged user namespace) for non-privileged procs (the app under test):
   it sees only its own processes (cannot read other procs' cmdlines or signal privileged procs), its
   escapees die with it, the Roboloop tree is read-only, the runs dir shows only this run's work/, ROS
   log, ROS home and tmp dirs, and sealed/, <work>/private, /sys/fs/cgroup and the user's runtime dir
   (systemd/D-Bus sockets) are hidden. Capabilities are dropped before the app is exec'd.
3. Separate-uid isolation needs root: not done (M3). Same-uid processes outside the sandbox (e.g. the
   author agent) can still read and write everything.
"""
from __future__ import annotations

import contextlib
import functools
import os
import re
import shlex
import shutil
import signal
import subprocess
import time
from pathlib import Path

CGROUP_FS = Path("/sys/fs/cgroup")
NS_FLAGS = ["--user", "--map-root-user", "--pid", "--fork", "--kill-child", "--mount-proc"]
SETPRIV = ["setpriv", "--bounding-set=-all", "--inh-caps=-all", "--no-new-privs", "--"]
# Sub-paths of the run dir an isolated proc can see (and write). Everything else under the runs dir is hidden.
EXPOSED = ("work", "logs/ros", "ros_home", "tmp")


def _mode() -> str:
    return os.environ.get("ROBOLOOP_ISOLATION", "auto")


@functools.lru_cache(maxsize=None)
def _cgroup_reason(mode: str) -> str | None:
    if mode == "none":
        return "disabled (ROBOLOOP_ISOLATION=none)"
    if not shutil.which("systemd-run"):
        return "systemd-run not found"
    try:
        proc = subprocess.run(["systemd-run", "--user", "--scope", "--quiet", "--collect", "--", "true"],
                              capture_output=True, text=True, timeout=15)
    except (OSError, subprocess.TimeoutExpired) as error:
        return f"systemd-run --user failed: {error}"
    return None if proc.returncode == 0 else f"systemd-run --user --scope failed: {proc.stderr.strip()[:200]}"


@functools.lru_cache(maxsize=None)
def _userns_reason(mode: str) -> str | None:
    if mode == "none":
        return "disabled (ROBOLOOP_ISOLATION=none)"
    for tool in ("unshare", "setpriv"):
        if not shutil.which(tool):
            return f"{tool} not found"
    try:
        proc = subprocess.run(["unshare", *NS_FLAGS, "sh", "-c",
                               f"mount -t tmpfs roboloop {CGROUP_FS} && exec {' '.join(SETPRIV)} true"],
                              capture_output=True, text=True, timeout=15)
    except (OSError, subprocess.TimeoutExpired) as error:
        return f"unshare failed: {error}"
    if proc.returncode != 0:
        return f"unprivileged user/PID namespaces unavailable: {proc.stderr.strip()[:200]}"
    return None


def cgroup_unavailable() -> str | None:
    """None if per-episode systemd scopes work here, else why not."""
    return _cgroup_reason(_mode())


def userns_unavailable() -> str | None:
    """None if non-privileged procs can run in a user+PID+mount namespace here, else why not."""
    return _userns_reason(_mode())


def summary() -> dict:
    cg, ns = cgroup_unavailable(), userns_unavailable()
    out = {"cgroup": "systemd user scope per proc, slice per episode" if cg is None else f"none: {cg}",
           "pidns": "non-privileged procs in user+pid+mount namespace" if ns is None else f"none: {ns}",
           "uid": "shared with the runner (separate-uid isolation is M3)"}
    warnings = []
    if cg:
        warnings.append(f"no cgroup isolation ({cg}); escapees are found only by the environment token")
    if ns:
        warnings.append(f"no namespace isolation ({ns}); the app can see and signal every same-uid process")
    out["warnings"] = warnings
    return out


def slice_name(token: str) -> str:
    return f"roboloop-{token}.slice"


def scope_prefix(token: str, index: int, name: str) -> list[str]:
    unit = f"roboloop-{token}-{index}-{re.sub(r'[^A-Za-z0-9_]', '_', name)[:40]}"
    return ["systemd-run", "--user", "--scope", "--quiet", "--collect", f"--slice={slice_name(token)}",
            f"--unit={unit}", "--"]


def sandbox_prefix(run_dir: Path, runs_dir: Path, root: Path) -> list[str]:
    """unshare + mount-setup wrapper; the proc's argv follows. pid 1 forwards SIGINT/SIGTERM to the proc."""
    q = shlex.quote
    run_dir, runs_dir, root = run_dir.resolve(), runs_dir.resolve(), root.resolve()
    lines = ["set -e"]
    under_runs = run_dir.is_relative_to(runs_dir)
    if under_runs:
        lines.append(f"exec 3<{q(str(run_dir))}")   # keeps the real run dir reachable once runs/ is hidden
    lines += [f"mount -c --rbind {q(str(root))} {q(str(root))}",
              f"mount -c -o remount,ro,bind {q(str(root))}"]
    for hidden in [root / "sealed"]:
        lines.append(f"[ ! -d {q(str(hidden))} ] || mount -t tmpfs -o mode=000,size=4k roboloop {q(str(hidden))}")
    if under_runs:
        lines.append(f"mount -t tmpfs -o mode=755,size=1m roboloop {q(str(runs_dir))}")
        for sub in EXPOSED:
            target = q(str(run_dir / sub))
            lines += [f"mkdir -p {target}", f"mount -c --bind /proc/self/fd/3/{sub} {target}"]
        private = q(str(run_dir / "work" / "private"))
        lines += [f"[ ! -d {private} ] || mount -t tmpfs -o mode=000,size=4k roboloop {private}",
                  "exec 3<&-", f"mount -c -o remount,ro,bind {q(str(runs_dir))}"]
    lines += [f"mount -t tmpfs -o mode=000,size=4k roboloop {CGROUP_FS}",
              f"[ ! -d /run/user/{os.getuid()} ] || mount -t tmpfs -o mode=000,size=4k roboloop /run/user/{os.getuid()}",
              'cd "$(pwd -P)" 2>/dev/null || cd /',
              "set +e",
              f'{" ".join(SETPRIV)} "$@" &',
              "c=$!",
              "trap 'kill -INT $c 2>/dev/null' INT",
              "trap 'kill -TERM $c 2>/dev/null' TERM",
              'while :; do wait "$c"; s=$?; kill -0 "$c" 2>/dev/null || exit "$s"; done']
    return ["unshare", *NS_FLAGS, "sh", "-c", "\n".join(lines), "roboloop-sandbox"]


# ---------------------------------------------------------------- membership and liveness

def proc_state(pid: int) -> str | None:
    """Kernel state letter (R, S, D, T = stopped, t = traced, Z, ...) or None if gone."""
    try:
        text = Path(f"/proc/{pid}/stat").read_text()
    except OSError:
        return None
    return text[text.rfind(")") + 2:].split(" ", 1)[0]


def cmdline(pid: int) -> str:
    try:
        return Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()[:200]
    except OSError:
        return "?"


def cgroup_of(pid: int, token: str) -> Path | None:
    try:
        for line in Path(f"/proc/{pid}/cgroup").read_text().splitlines():
            if line.startswith("0::") and f"roboloop-{token}" in line:
                return CGROUP_FS / line[3:].lstrip("/")
    except OSError:
        pass
    return None


def cgroup_pids(path: Path) -> list[int]:
    pids: list[int] = []
    if not path.is_dir():
        return pids
    for procs in [path / "cgroup.procs", *path.rglob("*/cgroup.procs")]:
        with contextlib.suppress(OSError, ValueError):
            pids += [int(x) for x in procs.read_text().split()]
    return sorted(set(pids))


def descendants(pid: int) -> list[int]:
    """pid and its descendants by parent pid (fallback when there is no cgroup)."""
    children: dict[int, list[int]] = {}
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            text = (entry / "stat").read_text()
        except OSError:
            continue
        ppid = int(text[text.rfind(")") + 2:].split(" ")[1])
        children.setdefault(ppid, []).append(int(entry.name))
    out, todo = [], [pid]
    while todo:
        p = todo.pop()
        out.append(p)
        todo += children.get(p, [])
    return out


class Members:
    """Tracks the processes of one ProcSpec (its scope's cgroup, else its descendants) over the episode."""

    def __init__(self, pid: int, token: str):
        self.pid, self.token = pid, token
        self.cgroup: Path | None = None
        self.first: dict[int, tuple[float, str]] = {}   # pid -> (first seen t, cmd)
        self.last: dict[int, float] = {}                 # pid -> last seen t
        self.at_ready: set[int] = set()
        self.ready_t: float | None = None
        self.stopped: dict[int, dict] = {}               # pid -> first time seen stopped

    def pids(self) -> list[int]:
        if self.cgroup is None:
            self.cgroup = cgroup_of(self.pid, self.token)
        if self.cgroup is not None:
            return cgroup_pids(self.cgroup)
        return descendants(self.pid) if proc_state(self.pid) not in (None, "Z") else []

    def sample(self, t: float, ready: bool = False) -> None:
        now = self.pids()
        for pid in now:
            state = proc_state(pid)
            if state is None or state in ("Z", "X"):
                continue
            if pid not in self.first:
                self.first[pid] = (t, cmdline(pid))
            self.last[pid] = t
            if state in ("T", "t") and pid not in self.stopped:
                self.stopped[pid] = {"pid": pid, "t": round(t, 3), "state": state, "cmd": self.first[pid][1]}
        if ready and self.ready_t is None:
            self.ready_t = t
            self.at_ready = {p for p in now if self.last.get(p) == t}

    def report(self, t_end: float, alive: bool, established_s: float = 2.0) -> dict:
        """Members alive at ready and still seen >= established_s later that are gone at the end vanished
        (helpers that exit during bring-up, e.g. controller spawners, are not counted)."""
        self.sample(t_end)
        vanished = []
        if self.ready_t is not None:
            for pid in sorted(self.at_ready):
                seen = self.last.get(pid, -1.0)
                if seen < t_end and seen - self.ready_t >= established_s:
                    vanished.append({"pid": pid, "last_seen": round(seen, 3), "cmd": self.first[pid][1]})
        return {"alive": alive, "members": len([p for p, s in self.last.items() if s == t_end]),
                "stopped": list(self.stopped.values()), "vanished": vanished,
                "cgroup": self.cgroup is not None}


# ---------------------------------------------------------------- teardown

def kill_slice(token: str, timeout_s: float = 5.0) -> tuple[list[str], list[int]]:
    """SIGKILL everything left in the episode's slice; return (names killed, pids still alive)."""
    proc = subprocess.run(["systemctl", "--user", "show", "-P", "ControlGroup", slice_name(token)],
                          capture_output=True, text=True)
    rel = proc.stdout.strip()
    path = CGROUP_FS / rel.lstrip("/") if rel else None
    left = cgroup_pids(path) if path else []
    names = [f"{pid} {cmdline(pid)}" for pid in left]
    if left and path is not None:
        try:
            (path / "cgroup.kill").write_text("1")
        except OSError:
            for pid in left:
                with contextlib.suppress(ProcessLookupError, PermissionError):
                    os.kill(pid, signal.SIGKILL)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and cgroup_pids(path):
            time.sleep(0.05)
    still = cgroup_pids(path) if path else []
    subprocess.run(["systemctl", "--user", "stop", slice_name(token)], capture_output=True)
    return names, still
