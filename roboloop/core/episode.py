"""One scored episode end to end: build, prepare, run, check, report, ledger."""
from __future__ import annotations

import hashlib
import json
import subprocess
import time
import traceback
from dataclasses import asdict
from pathlib import Path

from . import digest, isolate, ledger, report
from .bag import BagEpisode
from .checks import capture_inputs, derive_outcome, run_checks
from .digest import ROOT
from .runner import InfraError, run_episode


def repo_map(adapter, overrides: dict[str, Path] | None = None) -> dict[str, Path]:
    """Adapter repos by directory name, with NAME=PATH overrides (e.g. scratch worktrees) applied."""
    repos = {Path(r).name: Path(r).resolve() for r in getattr(adapter, "repos", [])}
    for name, path in (overrides or {}).items():
        if name not in repos:
            raise InfraError(f"--repo {name}: adapter has no repo named {name} (has {sorted(repos)})")
        repos[name] = Path(path).resolve()
    return repos


def new_run_dir(runs_dir: Path, adapter: str, scenario: str, k: int = 1, private: bool = False) -> Path:
    stamp = time.strftime("%Y%m%d-%H%M%S")
    runs_dir.mkdir(parents=True, exist_ok=True)
    while True:
        path = runs_dir / f"{stamp}-{adapter}-{scenario}-{k}"
        try:
            path.mkdir(mode=0o700 if private else 0o777)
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


def scenario_hash(scenario) -> str:
    sc = asdict(scenario)
    sc["data_dir"] = str(scenario.data_dir) if scenario.data_dir else None
    return hashlib.sha256(json.dumps(sc, sort_keys=True, default=str).encode()).hexdigest()[:16]


REDACTED = "<redacted>"


def redact(meta: dict, scenario) -> dict:
    """What is written to disk for a held-out episode: no id, params or seed (a hash instead), no launch
    command lines or process command lines (they carry the params)."""
    out = json.loads(json.dumps(meta, default=str))
    h = scenario_hash(scenario)
    out["scenario"] = {"id": f"heldout-{h}", "split": "heldout", "seed": REDACTED, "params": REDACTED,
                       "data_dir": None, "hash": h}
    for p in (out.get("launch") or {}).get("procs", []):
        p["cmd"], p["env"] = [REDACTED], {}
    for p in out.get("procs", []):
        for item in [*(p.get("liveness") or {}).get("stopped", []), *(p.get("liveness") or {}).get("vanished", [])]:
            item["cmd"] = REDACTED
    out["swept"] = [s.split(" ", 1)[0] + " " + REDACTED for s in out.get("swept", [])]
    out["leaks"] = [REDACTED] * len(out.get("leaks") or [])
    out.pop("proc_files", None)
    return out


def execute(adapter, adapter_dir: Path | None, scenario, runs_dir: Path, overrides: dict[str, Path] | None = None,
            note: str = "", kind: str = "run", k: int = 1, build: bool = True,
            domain_range: str | None = None) -> dict:
    """Run and score one episode. Returns episode meta (with outcome) plus report text.

    Held-out episodes: run dir named by split only and mode 0700, scenario/launch details redacted on disk
    and in the report, no per-episode ledger row (callers ledger aggregates only)."""
    heldout = scenario.split == "heldout"
    run_dir = new_run_dir(runs_dir, adapter.name, "heldout" if heldout else scenario.id, k, private=heldout)
    sc = asdict(scenario)
    sc["data_dir"] = str(scenario.data_dir) if scenario.data_dir else None
    meta: dict = {"adapter": adapter.name, "scenario": sc, "note": note, "kind": kind, "run_dir": str(run_dir),
                  "evaluator_digest": digest.evaluator_digest(adapter_dir), "built": False}
    generated = tuple(getattr(adapter, "generated", None) or ())
    disk = (lambda m: redact(m, scenario)) if heldout else (lambda m: m)
    results, errors = [], []
    area = None
    try:
        repos = repo_map(adapter, overrides)
        meta["repos"] = {n: str(p) for n, p in repos.items()}
        built_from = repos
        if getattr(adapter, "build_from_export", False):
            # Build and run from a clean export of exactly the digested files.
            built_from = {n: digest.export_repo(p, generated) for n, p in repos.items()}
            meta["export"] = {n: str(p) for n, p in built_from.items()}
        meta["code_digest"] = digest.code_digest(built_from, generated)
        if build:
            code = run_build(adapter, built_from, run_dir)
            meta["build_exit"] = code
            meta["build_failed"] = code not in (None, 0)
            if meta["build_failed"]:
                digest.clear_stamp(adapter.name, repos)
            else:
                digest.write_stamp(adapter.name, repos, meta["code_digest"], run_dir.name)
                meta["built"] = code == 0
        else:
            stamp = digest.read_stamp(adapter.name, repos)
            if not stamp or stamp.get("code_digest") != meta["code_digest"]:
                have = stamp.get("code_digest") if stamp else "nothing"
                raise InfraError(f"--no-build: the install was built from {have} but the tree is now "
                                 f"{meta['code_digest']}; run without --no-build")
            meta["built"] = "stamped"
        if not meta.get("build_failed"):
            # prepare() gets the work dir inside the episode's opaque area: every path the app can see is
            # free of the run name / scenario id. <run>/work points there until it is moved in afterwards.
            area = isolate.new_area(runs_dir)
            work_dir = area / "work"
            (run_dir / "work").symlink_to(work_dir)
            spec = adapter.prepare(scenario, work_dir, built_from)
            subs = {str(work_dir): "<work>", str(area): "<area>", str(run_dir): "<run>",
                    **{str(p): f"<repo:{n}>" for n, p in repos.items()},
                    **{str(p): f"<repo:{n}>" for n, p in built_from.items()}}
            procs = [{"name": p.name, "cmd": list(p.cmd), "env": dict(p.env)} for p in spec.procs]
            skip = [*repos.values(), *built_from.values(), run_dir, ROOT / "adapters"] + ([adapter_dir] if adapter_dir else [])
            meta["proc_files"] = digest.proc_files(procs, skip)
            meta["workspace_digest"] = digest.workspace_digest(built_from, procs, subs, meta["proc_files"], generated)
            meta.update(capture_inputs(adapter, repos, run_dir))
            write_meta(run_dir, disk(meta))
            seed = str(scenario.seed)
            secrets = [scenario.id, scenario_hash(scenario)] + ([seed] if len(seed) >= 4 else [])  # short seeds match noise
            meta.update(run_episode(spec, run_dir, runs_dir, domain_range, area=area,
                                    ro_paths=[*repos.values(), *built_from.values()], secrets=secrets))
        else:
            meta["workspace_digest"] = meta["code_digest"]
    except Exception as error:  # noqa: BLE001 - any Roboloop/host/adapter failure is infra_error
        meta["infra_error"] = f"{type(error).__name__}: {error}"
        (run_dir / "logs").mkdir(exist_ok=True)
        (run_dir / "logs" / "roboloop.log").write_text(traceback.format_exc())
    if area is not None:
        try:
            isolate.collect_area(area, run_dir)
        except Exception as error:  # noqa: BLE001 - area preserved; never abort a verify over it
            meta.setdefault("infra_error", f"collecting the episode area {area} failed: {type(error).__name__}: {error}")
            meta["area"] = str(area)
    write_meta(run_dir, disk(meta))
    if not meta.get("infra_error") and not meta.get("build_failed"):
        try:
            results, errors = run_checks(BagEpisode(run_dir, meta), adapter.checks())
        except Exception as error:  # noqa: BLE001 - the bag or episode could not be read: host side
            meta["infra_error"] = f"scoring failed: {type(error).__name__}: {error}"
    meta["outcome"] = derive_outcome(meta, results, errors)
    meta["check_errors"] = errors
    drift = digest.evaluator_drift(adapter_dir)
    if drift:
        meta["evaluator_warning"] = drift
    write_meta(run_dir, disk(meta))
    if heldout:
        meta["report_text"] = report.write(run_dir, disk(meta), report.redact_results(results), meta["outcome"],
                                           [e.split(":", 1)[0] for e in errors])
    else:
        meta["report_text"] = report.write(run_dir, meta, results, meta["outcome"], errors)
        ledger.append(runs_dir, ledger_row(meta, results, kind))
    return meta


def ledger_row(meta: dict, results, kind: str) -> dict:
    sc = meta.get("scenario", {})
    return {"kind": kind, "run": Path(meta.get("run_dir", "")).name, "adapter": meta.get("adapter"),
            "scenario": sc.get("id"), "split": sc.get("split"), "workspace_digest": meta.get("workspace_digest"),
            "code_digest": meta.get("code_digest"), "evaluator_digest": meta.get("evaluator_digest"),
            "note": meta.get("note", ""), "outcome": meta.get("outcome"), "built": meta.get("built"),
            "checks": {r.name: r.passed for r in results},
            **({"warning": meta["evaluator_warning"]} if meta.get("evaluator_warning") else {})}


def rescore(run_dir: Path, adapter, adapter_dir: Path | None) -> tuple[dict, list, str, list[str]]:
    meta = json.loads((run_dir / "episode.json").read_text())
    results, errors = [], []
    score_meta = meta
    if (meta.get("scenario") or {}).get("split") == "heldout":
        h = meta["scenario"].get("hash")
        match = [s for s in adapter.scenarios("heldout") if scenario_hash(s) == h]
        if not match:
            raise InfraError("held-out scenario of this run is not in the adapter's held-out set")
        sc = asdict(match[0])
        sc["data_dir"] = str(match[0].data_dir) if match[0].data_dir else None
        score_meta = {**meta, "scenario": sc}
    if not meta.get("infra_error") and not meta.get("build_failed"):
        results, errors = run_checks(BagEpisode(run_dir, score_meta), adapter.checks())
    return meta, results, derive_outcome(meta, results, errors), errors
