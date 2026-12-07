"""One scored episode end to end: build, prepare, run, check, report, ledger."""
from __future__ import annotations

import json
import subprocess
import time
import traceback
from dataclasses import asdict
from pathlib import Path

from . import digest, ledger, report
from .bag import BagEpisode
from .checks import capture_inputs, derive_outcome, run_checks
from .runner import InfraError, run_episode


def repo_map(adapter, overrides: dict[str, Path] | None = None) -> dict[str, Path]:
    """Adapter repos by directory name, with NAME=PATH overrides (e.g. scratch worktrees) applied."""
    repos = {Path(r).name: Path(r).resolve() for r in getattr(adapter, "repos", [])}
    for name, path in (overrides or {}).items():
        if name not in repos:
            raise InfraError(f"--repo {name}: adapter has no repo named {name} (has {sorted(repos)})")
        repos[name] = Path(path).resolve()
    return repos


def new_run_dir(runs_dir: Path, adapter: str, scenario: str, k: int = 1) -> Path:
    stamp = time.strftime("%Y%m%d-%H%M%S")
    while True:
        path = runs_dir / f"{stamp}-{adapter}-{scenario}-{k}"
        try:
            path.mkdir(parents=True)
            return path
        except FileExistsError:
            k += 1


def write_meta(run_dir: Path, meta: dict) -> None:
    (run_dir / "episode.json").write_text(json.dumps(meta, indent=2, default=str) + "\n")


def run_build(adapter, repos: dict[str, Path], run_dir: Path) -> int | None:
    cmd = adapter.build(repos)
    if not cmd:
        return None
    (run_dir / "logs").mkdir(parents=True, exist_ok=True)
    with open(run_dir / "logs" / "build.log", "wb") as log:
        return subprocess.run(cmd, cwd=run_dir, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT).returncode


def execute(adapter, adapter_dir: Path | None, scenario, runs_dir: Path, overrides: dict[str, Path] | None = None,
            note: str = "", kind: str = "run", k: int = 1, build: bool = True,
            domain_range: str | None = None) -> dict:
    """Run and score one episode. Returns episode meta (with outcome) plus report text."""
    run_dir = new_run_dir(runs_dir, adapter.name, scenario.id, k)
    sc = asdict(scenario)
    sc["data_dir"] = str(scenario.data_dir) if scenario.data_dir else None
    meta: dict = {"adapter": adapter.name, "scenario": sc, "note": note, "kind": kind, "run_dir": str(run_dir),
                  "evaluator_digest": digest.evaluator_digest(adapter_dir)}
    results, errors = [], []
    try:
        repos = repo_map(adapter, overrides)
        meta["repos"] = {n: str(p) for n, p in repos.items()}
        meta["code_digest"] = digest.code_digest(repos)
        if build:
            code = run_build(adapter, repos, run_dir)
            meta["build_exit"] = code
            meta["build_failed"] = code not in (None, 0)
        if not meta.get("build_failed"):
            work_dir = run_dir / "work"
            work_dir.mkdir()
            spec = adapter.prepare(scenario, work_dir, repos)
            subs = {str(work_dir): "<work>", str(run_dir): "<run>", **{str(p): f"<repo:{n}>" for n, p in repos.items()}}
            procs = [{"name": p.name, "cmd": list(p.cmd), "env": dict(p.env)} for p in spec.procs]
            meta["workspace_digest"] = digest.workspace_digest(repos, procs, subs)
            meta.update(capture_inputs(adapter, repos, run_dir))
            write_meta(run_dir, meta)
            meta.update(run_episode(spec, run_dir, runs_dir, domain_range))
        else:
            meta["workspace_digest"] = meta["code_digest"]
    except Exception as error:  # noqa: BLE001 - any Roboloop/host/adapter failure is infra_error
        meta["infra_error"] = f"{type(error).__name__}: {error}"
        (run_dir / "logs").mkdir(exist_ok=True)
        (run_dir / "logs" / "roboloop.log").write_text(traceback.format_exc())
    write_meta(run_dir, meta)
    if not meta.get("infra_error") and not meta.get("build_failed"):
        try:
            results, errors = run_checks(BagEpisode(run_dir, meta), adapter.checks())
        except Exception as error:  # noqa: BLE001
            errors = [f"scoring failed: {type(error).__name__}: {error}"]
    meta["outcome"] = derive_outcome(meta, results, errors)
    meta["check_errors"] = errors
    write_meta(run_dir, meta)
    meta["report_text"] = report.write(run_dir, meta, results, meta["outcome"], errors)
    ledger.append(runs_dir, ledger_row(meta, results, kind))
    return meta


def ledger_row(meta: dict, results, kind: str) -> dict:
    sc = meta.get("scenario", {})
    return {"kind": kind, "run": Path(meta.get("run_dir", "")).name, "adapter": meta.get("adapter"),
            "scenario": sc.get("id"), "split": sc.get("split"), "workspace_digest": meta.get("workspace_digest"),
            "code_digest": meta.get("code_digest"), "evaluator_digest": meta.get("evaluator_digest"),
            "note": meta.get("note", ""), "outcome": meta.get("outcome"),
            "checks": {r.name: r.passed for r in results}}


def rescore(run_dir: Path, adapter, adapter_dir: Path | None) -> tuple[dict, list, str, list[str]]:
    meta = json.loads((run_dir / "episode.json").read_text())
    results, errors = [], []
    if not meta.get("infra_error") and not meta.get("build_failed"):
        results, errors = run_checks(BagEpisode(run_dir, meta), adapter.checks())
    return meta, results, derive_outcome(meta, results, errors), errors
