"""Workspace and evaluator digests (supersedes rah's app_digest, which hashed only *.py)."""
from __future__ import annotations

import hashlib
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def _git(repo: Path, *args: str) -> bytes:
    proc = subprocess.run(["git", "-C", str(repo), *args], capture_output=True)
    if proc.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)} failed in {repo}: {proc.stderr.decode().strip()}")
    return proc.stdout


def repo_state(repo: Path) -> str:
    """Tree of HEAD + uncommitted diff + untracked files: changes iff the checked-out content changes."""
    h = hashlib.sha256()
    h.update(_git(repo, "rev-parse", "HEAD^{tree}").strip())
    h.update(hashlib.sha256(_git(repo, "diff", "HEAD", "--binary")).digest())
    for rel in sorted(_git(repo, "ls-files", "--others", "--exclude-standard", "-z").split(b"\0")):
        if not rel:
            continue
        h.update(rel)
        path = repo / rel.decode()
        if path.is_file():
            h.update(hashlib.sha256(path.read_bytes()).digest())
    return h.hexdigest()


def code_digest(repos: dict[str, Path]) -> str:
    h = hashlib.sha256()
    for name in sorted(repos):
        h.update(name.encode() + b"\0" + repo_state(Path(repos[name])).encode())
    return h.hexdigest()[:16]


def normalize_launch(procs: list[dict], substitutions: dict[str, str]) -> list:
    """Launch commands with per-run paths (work dir, repo checkouts) replaced by stable placeholders."""
    text = json.dumps([[p["name"], p["cmd"], p.get("env", {})] for p in procs], sort_keys=True)
    for path, placeholder in sorted(substitutions.items(), key=lambda kv: -len(kv[0])):
        if path:
            text = text.replace(path, placeholder)
    return json.loads(text)


def workspace_digest(repos: dict[str, Path], procs: list[dict], substitutions: dict[str, str]) -> str:
    h = hashlib.sha256(code_digest(repos).encode())
    h.update(json.dumps(normalize_launch(procs, substitutions), sort_keys=True).encode())
    return h.hexdigest()[:16]


def tree_digest(paths: list[Path]) -> str:
    h = hashlib.sha256()
    for base in paths:
        files = [base] if base.is_file() else sorted(p for p in base.rglob("*") if p.is_file())
        for f in files:
            if "__pycache__" in f.parts or f.suffix == ".pyc":
                continue
            h.update(str(f.relative_to(base.parent)).encode() + b"\0")
            h.update(hashlib.sha256(f.read_bytes()).digest())
    return h.hexdigest()[:16]


def evaluator_digest(adapter_dir: Path | None) -> str:
    return tree_digest([ROOT / "roboloop" / "core"] + ([adapter_dir] if adapter_dir else []))
