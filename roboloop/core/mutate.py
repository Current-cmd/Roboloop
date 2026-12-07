"""Mutation runner: each seeded bad patch is applied in a scratch git worktree, never the real checkout."""
from __future__ import annotations

import shutil
import subprocess
import time
from pathlib import Path

from .digest import ROOT
from .episode import execute
from .runner import InfraError

SCRATCH = ROOT / ".scratch"


def _git(repo: Path, *args: str) -> None:
    proc = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True)
    if proc.returncode != 0:
        raise InfraError(f"git {' '.join(args)} in {repo}: {proc.stderr.strip()}")


def run_mutant(adapter, adapter_dir: Path | None, mutant, scenario, runs_dir: Path, note: str = "",
               domain_range: str | None = None, scratch: Path = SCRATCH) -> dict:
    """Returns {"mutant", "expect", "outcome", "caught", "run_dir"}."""
    repo = Path(mutant.repo).resolve()
    name = repo.name
    scratch.mkdir(parents=True, exist_ok=True)
    tree = scratch / f"{adapter.name}-{mutant.name}-{time.strftime('%Y%m%d-%H%M%S')}"
    _git(repo, "worktree", "add", "--detach", str(tree), "HEAD")
    try:
        _git(tree, "apply", "--whitespace=nowarn", str(Path(mutant.patch).resolve()))
        meta = execute(adapter, adapter_dir, scenario, runs_dir, overrides={name: tree},
                       note=note or f"mutant {mutant.name}", kind="mutant", domain_range=domain_range)
    finally:
        subprocess.run(["git", "-C", str(repo), "worktree", "remove", "--force", str(tree)], capture_output=True)
        if tree.exists():
            shutil.rmtree(tree, ignore_errors=True)
        subprocess.run(["git", "-C", str(repo), "worktree", "prune"], capture_output=True)
    return {"mutant": mutant.name, "expect": mutant.expect, "outcome": meta["outcome"],
            "caught": meta["outcome"] == mutant.expect, "run_dir": meta["run_dir"]}
