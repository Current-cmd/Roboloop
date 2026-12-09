"""Workspace and evaluator digests (supersedes rah's app_digest, which hashed only *.py)."""
from __future__ import annotations

import fnmatch
import hashlib
import json
import os
import shlex
import shutil
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


# Never digested: VCS metadata, colcon output at the repo root, Python bytecode. Everything else in the
# repo is, tracked or not, git-ignored or not (colcon installs ignored files too).
ROOT_EXCLUDES = ("build", "install", "log")
ANY_EXCLUDES = (".git", "__pycache__")


def scratch_dir() -> Path:
    return Path(os.environ.get("ROBOLOOP_SCRATCH", ROOT / ".scratch"))


def _git(repo: Path, *args: str) -> bytes:
    proc = subprocess.run(["git", "-C", str(repo), *args], capture_output=True)
    if proc.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)} failed in {repo}: {proc.stderr.decode().strip()}")
    return proc.stdout


def _excluded(rel: str, generated: tuple[str, ...]) -> bool:
    parts = rel.split("/")
    if parts[0] in ROOT_EXCLUDES and len(parts) > 1:
        return True
    if any(p in ANY_EXCLUDES for p in parts) or rel.endswith(".pyc"):
        return True
    return any(fnmatch.fnmatch(rel, g) or rel.startswith(g.rstrip("/") + "/") for g in generated)


def digest_files(repo: Path, generated=()) -> list[str]:
    """Every file in the repo (tracked + untracked + git-ignored; a non-git dir is walked), minus the
    explicit excludes and the adapter's `generated` globs. Sorted repo-relative paths."""
    repo, generated = Path(repo), tuple(generated or ())
    if not repo.is_dir():
        raise FileNotFoundError(f"repo path {repo} does not exist")
    if (repo / ".git").exists():
        listed = [r for r in _git(repo, "ls-files", "-co", "-z").decode(errors="surrogateescape").split("\0") if r]
    else:
        listed = [str(p.relative_to(repo)) for p in repo.rglob("*") if p.is_file() or p.is_symlink()]
    out = set()
    for rel in listed:
        path = repo / rel
        if path.is_dir() and not path.is_symlink():   # nested repo / submodule: walk it
            out.update(str(f.relative_to(repo)) for f in path.rglob("*") if f.is_file() or f.is_symlink())
        elif path.is_file() or path.is_symlink():
            out.add(rel.rstrip("/"))
    return sorted(r for r in out if not _excluded(r, generated))


def _file_entry(path: Path) -> bytes:
    if path.is_symlink():
        return b"L" + os.readlink(path).encode()
    mode = b"x" if os.access(path, os.X_OK) else b"f"
    return mode + hashlib.sha256(path.read_bytes()).digest()


def repo_state(repo: Path, generated=()) -> str:
    """Hash of every digested file's path, mode and content: changes iff what can be built changes."""
    h = hashlib.sha256()
    for rel in digest_files(repo, generated):
        h.update(rel.encode(errors="surrogateescape") + b"\0" + _file_entry(Path(repo) / rel) + b"\0")
    return h.hexdigest()


def code_digest(repos: dict[str, Path], generated=()) -> str:
    h = hashlib.sha256()
    for name in sorted(repos):
        h.update(name.encode() + b"\0" + repo_state(Path(repos[name]), generated).encode())
    return h.hexdigest()[:16]


def export_repo(repo: Path, generated=(), dest_root: Path | None = None, keep: int = 12) -> Path:
    """Copy exactly the digested files of repo to <scratch>/exports/<state>-<name>/<name>/ (cached by content)
    and return that path, so an adapter that builds from it builds exactly what was digested."""
    repo = Path(repo).resolve()
    dest_root = dest_root or scratch_dir() / "exports"
    files = digest_files(repo, generated)
    state = repo_state(repo, generated)
    final = dest_root / f"{state[:20]}-{repo.name}" / repo.name   # keyed by content AND name
    if (final.parent / ".complete").is_file():
        return final
    dest_root.mkdir(parents=True, exist_ok=True)
    tmp = Path(tempfile.mkdtemp(prefix=".tmp-", dir=dest_root))
    for rel in files:
        src, dst = repo / rel, tmp / repo.name / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        if src.is_symlink():
            os.symlink(os.readlink(src), dst)
        else:
            shutil.copy2(src, dst)
    if repo_state(tmp / repo.name, generated) != state:
        shutil.rmtree(tmp, ignore_errors=True)
        raise RuntimeError(f"{repo} changed while it was exported")
    (tmp / ".complete").write_text(str(repo) + "\n")
    shutil.rmtree(final.parent, ignore_errors=True)
    os.replace(tmp, final.parent)
    olds = sorted((d for d in dest_root.iterdir() if d.is_dir() and not d.name.startswith(".")),
                  key=lambda d: d.stat().st_mtime)
    for old in olds[:-keep]:
        if old != final.parent:
            shutil.rmtree(old, ignore_errors=True)
    return final


def proc_files(procs: list[dict], skip: list[Path]) -> dict[str, str]:
    """sha256 of every existing file a proc cmd names (also inside `bash -c` strings and as NAME:=PATH /
    --opt=PATH values) that lies outside `skip` (repos, adapter dirs, the run dir), e.g. wrapper scripts."""
    skip_r = [Path(s).resolve() for s in skip if s]
    found: dict[str, str] = {}
    for p in procs:
        tokens = []
        for arg in p.get("cmd", []):
            try:
                tokens += shlex.split(arg) if (" " in arg or ";" in arg) else [arg]
            except ValueError:
                tokens.append(arg)
        for tok in tokens:
            cand = tok.rsplit("=", 1)[-1] if "=" in tok else tok
            if not cand.startswith("/"):
                continue
            path = Path(cand)
            try:
                if not path.is_file():
                    continue
                real = path.resolve()
                if any(real.is_relative_to(s) or path.is_relative_to(s) for s in skip_r):
                    continue
                if str(path) not in found:
                    found[str(path)] = hashlib.sha256(real.read_bytes()).hexdigest()
            except OSError:
                continue
    return dict(sorted(found.items()))


def normalize_launch(procs: list[dict], substitutions: dict[str, str]) -> list:
    """Launch commands with per-run paths (work dir, repo checkouts) replaced by stable placeholders."""
    text = json.dumps([[p["name"], p["cmd"], p.get("env", {})] for p in procs], sort_keys=True)
    for path, placeholder in sorted(substitutions.items(), key=lambda kv: -len(kv[0])):
        if path:
            text = text.replace(path, placeholder)
    return json.loads(text)


def workspace_digest(repos: dict[str, Path], procs: list[dict], substitutions: dict[str, str],
                     files: dict[str, str] | None = None, generated=()) -> str:
    """code digest + launch commands (per-run paths normalised) + contents of files the commands name."""
    h = hashlib.sha256(code_digest(repos, generated).encode())
    h.update(json.dumps(normalize_launch(procs, substitutions), sort_keys=True).encode())
    if files:
        norm = {normalize_text(k, substitutions): v for k, v in files.items()}
        h.update(json.dumps(norm, sort_keys=True).encode())
    return h.hexdigest()[:16]


def normalize_text(text: str, substitutions: dict[str, str]) -> str:
    for path, placeholder in sorted(substitutions.items(), key=lambda kv: -len(kv[0])):
        if path:
            text = text.replace(path, placeholder)
    return text


# ---------------------------------------------------------------- build stamps (--no-build safety)

def _stamp_path(adapter: str, repos: dict[str, Path]) -> Path:
    key = json.dumps([adapter, sorted(str(Path(p).resolve()) for p in repos.values())])
    return scratch_dir() / "build_stamps" / (hashlib.sha256(key.encode()).hexdigest()[:24] + ".json")


def write_stamp(adapter: str, repos: dict[str, Path], digest: str, run: str) -> None:
    path = _stamp_path(adapter, repos)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps({"adapter": adapter, "repos": {n: str(p) for n, p in repos.items()},
                               "code_digest": digest, "run": run}) + "\n")
    os.replace(tmp, path)


def clear_stamp(adapter: str, repos: dict[str, Path]) -> None:
    _stamp_path(adapter, repos).unlink(missing_ok=True)


def read_stamp(adapter: str, repos: dict[str, Path]) -> dict | None:
    try:
        return json.loads(_stamp_path(adapter, repos).read_text())
    except (OSError, ValueError):
        return None


def _tree_entries(base: Path) -> list[tuple[str, bytes]]:
    files = [base] if base.is_file() else sorted(p for p in base.rglob("*") if p.is_file())
    out = []
    for f in files:
        if "__pycache__" in f.parts or f.suffix == ".pyc":
            continue
        out.append((str(f.relative_to(base.parent)), hashlib.sha256(f.read_bytes()).digest()))
    return out


def _entries_digest(groups: list[list[tuple[str, bytes]]]) -> str:
    h = hashlib.sha256()
    for entries in groups:
        for rel, sha in entries:
            h.update(rel.encode() + b"\0")
            h.update(sha)
    return h.hexdigest()[:16]


def tree_digest(paths: list[Path]) -> str:
    return _entries_digest([_tree_entries(base) for base in paths])


# Provenance: the evaluator digest is pinned per process. Core files are hashed when this module is
# imported (with the rest of the core), an adapter's files when it is first asked for (right after the
# CLI loads it). Edits on disk during a long command don't change what is recorded; they are reported by
# evaluator_drift().
CORE_DIR = ROOT / "roboloop" / "core"
_CORE_AT_IMPORT = _tree_entries(CORE_DIR)
_ADAPTER_PINS: dict[str, list[tuple[str, bytes]]] = {}


def pin_adapter(adapter_dir: Path | None) -> None:
    if adapter_dir is not None:
        _ADAPTER_PINS.setdefault(str(Path(adapter_dir).resolve()), _tree_entries(Path(adapter_dir)))


def evaluator_digest(adapter_dir: Path | None) -> str:
    """Digest of the evaluator code this process runs (core at import + adapter at load)."""
    groups = [_CORE_AT_IMPORT]
    if adapter_dir is not None:
        pin_adapter(adapter_dir)
        groups.append(_ADAPTER_PINS[str(Path(adapter_dir).resolve())])
    return _entries_digest(groups)


def evaluator_digest_on_disk(adapter_dir: Path | None) -> str:
    return tree_digest([CORE_DIR] + ([Path(adapter_dir)] if adapter_dir else []))


def evaluator_drift(adapter_dir: Path | None) -> str | None:
    """Warning text if the evaluator files on disk no longer match what this process loaded."""
    pinned, disk = evaluator_digest(adapter_dir), evaluator_digest_on_disk(adapter_dir)
    return None if pinned == disk else f"evaluator code changed on disk during this command ({pinned} loaded, {disk} on disk)"
