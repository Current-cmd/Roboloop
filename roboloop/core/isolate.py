"""Per-episode process isolation, best effort, with what is missing recorded in episode.json.

1. cgroup: every proc the runner starts runs in a systemd user scope under the slice
   roboloop-<token>.slice. Teardown kills the whole slice (cgroup.kill) and checks it is empty, so a
   setsid/env -i escapee cannot outlive the episode. Without a working `systemd-run --user`, the runner
   falls back to the process group + environment-token sweep.
2. PID + mount namespace (unprivileged user namespace) for non-privileged procs (the app under test):
   it sees only its own processes (cannot read other procs' cmdlines or signal privileged procs), its
   escapees die with it, the Roboloop tree is read-only, host /tmp, the runs dir, .scratch, sealed/,
   ~/.cache/roboloop, ~/.ros, /sys/fs/cgroup and the user's runtime dir (systemd/D-Bus sockets) are
   replaced by empty tmpfs, with only this episode's opaque area (work, tmp, ROS home, ROS log) and the
   read-only paths it needs (repos, installs) bound back. Capabilities are dropped before exec.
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
import uuid
from pathlib import Path

CGROUP_FS = Path("/sys/fs/cgroup")
NS_FLAGS = ["--user", "--map-root-user", "--pid", "--fork", "--kill-child", "--mount-proc"]
SETPRIV = ["setpriv", "--bounding-set=-all", "--inh-caps=-all", "--no-new-privs", "--"]
# The app-visible part of an episode lives in an opaque area, runs/.areas/<random id>/, so no path or env
# value the app can see carries the run name, scenario id or seed. It is moved into the run dir after
# teardown (collect_area): work -> <run>/work, tmp, ros_home, ros_log -> <run>/logs/ros, logs/* -> <run>/logs,
# bag -> <run>/bag. Only EXPOSED is bound into the sandbox, and only sandboxed procs get the exposed ROS
# log/home/tmp dirs; the recorder, monitor and privileged procs use core/* (their logs name the bag path,
# scenario args, ...), and the recorder writes the bag here too so even its path names no run.
AREA_DIRS = ("work", "tmp", "ros_home", "ros_log", "logs", "core/ros_log", "core/ros_home", "core/tmp")
EXPOSED = ("work", "tmp", "ros_home", "ros_log")   # bound read-write into the sandbox


def area_env(area: Path, sandboxed: bool) -> dict[str, str]:
    base = Path(area) if sandboxed else Path(area) / "core"
    return {"ROS_LOG_DIR": str(base / "ros_log"), "ROS_HOME": str(base / "ros_home"), "TMPDIR": str(base / "tmp")}


def scan_exposed(area: Path, needles: list[str], max_bytes: int = 5_000_000) -> list[str]:
    """Files the sandbox could read (exposed area dirs, minus work/private) that contain a needle
    (run dir name, scenario id, seed): 'relpath: needle'. Empty means nothing leaked through them."""
    needles = [n for n in dict.fromkeys(needles) if n]
    hits = []
    for sub in EXPOSED:
        base = Path(area) / sub
        for f in sorted(base.rglob("*")) if base.is_dir() else []:
            rel = f.relative_to(area)
            if rel.parts[:2] == ("work", "private") or not f.is_file() or f.is_symlink():
                continue
            try:
                if f.stat().st_size > max_bytes:
                    continue
                data = f.read_bytes()
            except OSError:
                continue
            for n in needles:
                if n.encode() in data or n in str(rel):
                    hits.append(f"{rel}: {n}")
    return hits


def new_area(runs_dir: Path) -> Path:
    area = Path(runs_dir) / ".areas" / uuid.uuid4().hex[:16]
    area.mkdir(parents=True, mode=0o700)
    for sub in AREA_DIRS:
        (area / sub).mkdir(parents=True, exist_ok=True)
    return area


def _merge(src: Path, dest: Path) -> None:
    """Move src into dest. Directories merge recursively; any other collision (e.g. launch's `latest`
    symlink written by both the app and a privileged `ros2 launch`) keeps both: src as <name>.<n>."""
    if not dest.exists() and not dest.is_symlink():
        dest.parent.mkdir(parents=True, exist_ok=True)
        os.replace(src, dest)
        return
    if src.is_dir() and not src.is_symlink() and dest.is_dir() and not dest.is_symlink():
        for child in sorted(src.iterdir()):
            _merge(child, dest / child.name)
        src.rmdir()
        return
    n = 1
    while (dest.parent / f"{dest.name}.{n}").exists() or (dest.parent / f"{dest.name}.{n}").is_symlink():
        n += 1
    os.replace(src, dest.parent / f"{dest.name}.{n}")


def collect_area(area: Path, run_dir: Path) -> None:
    """Move the area's contents into the run dir (same filesystem) and remove it. Idempotent. On error
    the rest of the area stays where it is (the caller makes the episode infra_error)."""
    if not area.is_dir():
        return
    moves = [("work", run_dir / "work"), ("tmp", run_dir / "tmp"), ("ros_home", run_dir / "ros_home"),
             ("ros_log", run_dir / "logs" / "ros"), ("bag", run_dir / "bag"),
             ("core/ros_log", run_dir / "logs" / "ros"), ("core/tmp", run_dir / "tmp"),
             ("core/ros_home", run_dir / "ros_home"), ("logs", run_dir / "logs")]
    for name, dest in moves:
        src = area / name
        if not src.exists():
            continue
        if dest.is_symlink() and not dest.exists() or (dest.is_symlink() and dest.resolve() == src.resolve()):
            dest.unlink()
        _merge(src, dest)
    shutil.rmtree(area, ignore_errors=True)


def masked_roots(runs_dir: Path, root: Path) -> list[tuple[Path, str]]:
    """Host paths replaced by an empty tmpfs inside the sandbox (mode), parents before children."""
    home = Path.home()
    roots = [(Path("/tmp"), "1777"), (Path("/var/tmp"), "1777"), (runs_dir, "755"), (root / ".scratch", "755"), (root / "sealed", "000"),
             (home / ".cache" / "roboloop", "755"), (home / ".ros", "000"), (CGROUP_FS, "000"),
             (Path(f"/run/user/{os.getuid()}"), "000")]
    return sorted(((p.resolve(), m) for p, m in roots), key=lambda pm: len(pm[0].parts))


def referenced_paths(cmds: list[list[str]], masks: list[Path]) -> list[Path]:
    """Existing absolute paths named by a proc (args, `bash -c` strings, NAME:=PATH, env values) that a
    mask would hide: they are exposed read-only. A ROS setup script exposes its install dir."""
    found = []
    for cmd in cmds:
        tokens = []
        for arg in cmd:
            try:
                tokens += shlex.split(arg) if (" " in arg or ";" in arg) else [arg]
            except ValueError:
                tokens.append(arg)
        for tok in tokens:
            cand = tok.rsplit("=", 1)[-1] if "=" in tok else tok
            if not cand.startswith("/") or "*" in cand:
                continue
            path = Path(cand)
            try:
                if not path.exists():
                    continue
                if path.is_file() and (path.name.startswith(("setup.", "local_setup."))):
                    path = path.parent
                real = path.resolve()
            except OSError:
                continue
            if any(real != m and real.is_relative_to(m) for m in masks):
                found.append(real)
    return found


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
    for tool in ("unshare", "setpriv", "findmnt", "mountpoint"):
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


def sandbox_prefix(area: Path, runs_dir: Path, root: Path, ro_paths=()) -> list[str]:
    """unshare + mount-setup wrapper; the proc's argv follows. pid 1 forwards SIGINT/SIGTERM to the proc.

    Inside: every mount is read-only ($HOME, the Roboloop tree, ...); /tmp and /var/tmp are private
    writable tmpfs; the runs dir, Roboloop/.scratch, sealed/, ~/.cache/roboloop, ~/.ros, /sys/fs/cgroup
    and /run/user/<uid> are replaced by empty tmpfs; then the
    area's work/tmp/ros_home/ros_log are bound back read-write and ro_paths read-only (only those inside a
    mask; everything else is visible anyway); <area>/work/private is hidden. Nothing in this script names
    the run dir (it is pid 1's argv, readable inside)."""
    q = shlex.quote
    area, runs_dir, root = Path(area).resolve(), Path(runs_dir).resolve(), Path(root).resolve()
    masks = [(p, m) for p, m in masked_roots(runs_dir, root) if p.is_dir()]
    mask_paths = [p for p, _ in masks]
    binds: list[tuple[Path, bool]] = [(area / sub, True) for sub in EXPOSED]
    ro = sorted({Path(p).resolve() for p in ro_paths if Path(p).exists()}, key=lambda p: len(p.parts))
    for path in ro:
        hidden = any(path != m and path.is_relative_to(m) for m in mask_paths)
        covered = any(path.is_relative_to(b) for b, _ in binds)
        if hidden and not covered:
            binds.append((path, False))
    lines = ["set -e"]
    for n, (src, _) in enumerate(binds, start=3):
        lines.append(f"exec {n}<{q(str(src))}")
    # No persistent writable filesystem: every mount read-only ($HOME included; snap squashfs already is),
    # except /proc, /sys, /dev and /dev/shm (FastDDS needs the host's /dev/shm for discovery with
    # ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; files left there are removed at teardown, clean_shm).
    lines.append('for t in $(findmnt -rno TARGET); do case "$t" in /proc|/proc/*|/sys|/sys/*|/dev|/dev/*) ;; '
                 '*) mount -c -o remount,ro,bind "$t" 2>/dev/null || true ;; esac; done')
    for path, mode in masks:
        lines.append(f"[ ! -d {q(str(path))} ] || mount -t tmpfs -o mode={mode},size=8m roboloop {q(str(path))}")
    for n, (src, rw) in enumerate(binds, start=3):
        t = q(str(src))
        if src.is_dir():
            lines.append(f"mkdir -p {t}")
        else:
            lines += [f"mkdir -p {q(str(src.parent))}", f": > {t}"]
        lines.append(f"mount -c --bind /proc/self/fd/{n} {t}")
        # a bind inherits the source mount's read-only flag (everything was remounted ro above)
        lines.append(f"mount -c -o remount,{'rw' if rw else 'ro'},bind {t}")
    private = q(str(area / "work" / "private"))
    lines.append(f"[ ! -d {private} ] || mount -t tmpfs -o mode=000,size=4k roboloop {private}")
    for n in range(3, 3 + len(binds)):
        lines.append(f"exec {n}<&-")
    for path, mode in masks:
        if mode != "1777":   # /tmp and /var/tmp stay writable (private, gone with the namespace)
            lines.append(f"! mountpoint -q {q(str(path))} || mount -c -o remount,ro,bind {q(str(path))}")
    lines += ['cd "$(pwd -P)" 2>/dev/null || cd /',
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

SHM = Path("/dev/shm")


def _held_inodes() -> set[tuple[int, int]]:
    """(dev, inode) of /dev/shm files any readable live process has open or mapped."""
    held = set()
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        paths = set()
        with contextlib.suppress(OSError):
            for line in (entry / "maps").read_text().splitlines():
                if "/dev/shm/" in line:
                    paths.add(line[line.index("/dev/shm/"):].replace(" (deleted)", ""))
        with contextlib.suppress(OSError):
            for fd in (entry / "fd").iterdir():
                with contextlib.suppress(OSError):
                    target = os.readlink(fd)
                    if target.startswith("/dev/shm/"):
                        paths.add(target)
        for path in paths:
            with contextlib.suppress(OSError):
                st = os.stat(path)
                held.add((st.st_dev, st.st_ino))
    return held


def clean_shm(since: float, shm: Path = SHM) -> list[str]:
    """Remove files in the host /dev/shm that this user created at/after `since` (epoch s) and that no live
    process holds: a sandboxed app must not carry state from one episode to the next through /dev/shm.
    Live DDS segments of other processes are held (mapped) and stay."""
    if not shm.is_dir():
        return []
    held = _held_inodes()
    removed = []
    for f in shm.iterdir():
        try:
            st = f.lstat()
            if st.st_uid != os.getuid() or st.st_ctime < since - 1.0 or (st.st_dev, st.st_ino) in held:
                continue
            if f.is_dir() and not f.is_symlink():
                shutil.rmtree(f)
            else:
                f.unlink()
            removed.append(f.name)
        except OSError:
            continue
    return removed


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
