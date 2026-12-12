"""report.txt (<= 40 lines, in the style of rah's format_summary, Apache-2.0) and report.json."""
from __future__ import annotations

import json
from dataclasses import asdict
from pathlib import Path

from .adapter_api import CheckResult

MAX_LINES = 40


def _metrics(m: dict) -> str:
    return " ".join(f"{k}={v:g}" if isinstance(v, (int, float)) else f"{k}={v}" for k, v in list(m.items())[:4])


def format_report(meta: dict, results: list[CheckResult], outcome: str, errors: list[str] | None = None) -> str:
    sc = meta.get("scenario", {})
    t = meta.get("timings", {})
    lines = [
        f"{meta.get('adapter', '?')} / {sc.get('id', '?')} ({sc.get('split', '?')}, seed {sc.get('seed', '?')})"
        f" @ {meta.get('workspace_digest', '?')}  ->  {outcome}",
        f"domain {meta.get('domain_id', '?')}  ready {t.get('t_ready', '-')}s  end {t.get('t_end', '-')}s"
        f"  done: {meta.get('done_reason', '-')}",
    ]
    if meta.get("infra_error"):
        lines.append(f"infra error: {meta['infra_error']}"[:200])
    gating_fails = [r.name for r in results if r.gating and r.trusted and not r.passed]
    if gating_fails and not outcome.startswith("check_failed:"):
        # the label is the first applicable outcome (e.g. stalled); still name every failing gating check
        lines.append(f"also failing (gating): {', '.join(gating_fails)}"[:200])
    for w in (meta.get("isolation") or {}).get("warnings", []):
        lines.append(f"warning: {w}"[:200])
    for e in errors or []:
        lines.append(e[:200])
    for p in meta.get("procs", []):
        if p.get("exited_self") and p.get("exit_code") not in (0, None):
            lines.append(f"proc {p['name']} exited {p['exit_code']} (logs/{p['name']}.log)")
    if meta.get("swept"):
        lines.append(f"swept {len(meta['swept'])} leftover process(es)")
    lines.append(f"{'check':<22} {'result':<6} flags")
    for r in results:
        flags = ",".join(f for f, on in (("untrusted", not r.trusted), ("non-gating", not r.gating),
                                         ("unverified", r.status == "unverified")) if on)
        lines.append(f"{r.name:<22} {'PASS' if r.passed else 'FAIL':<6} {flags:<12} {_metrics(r.metrics)}".rstrip())
    # Evidence: first the first line of every failing check (gating first), then more lines while room lasts.
    failing = sorted((r for r in results if not r.passed), key=lambda r: not (r.gating and r.trusted))
    tail = [f"run dir: {meta.get('run_dir', '?')}"]
    room = MAX_LINES - len(lines) - len(tail)
    picked: list[list[str]] = [[] for _ in failing]
    used, depth = 0, 0
    while used < room and any(len(r.evidence) > depth for r in failing) and depth < 4:
        for idx, r in enumerate(failing):
            if depth < len(r.evidence) and used < room:
                ev = r.evidence[depth]
                picked[idx].append(f"  {r.name} t={ev.t:.1f}s: {ev.msg}"[:160])
                used += 1
        depth += 1
    detail = [line for group in picked for line in group]
    hidden = sum(len(r.evidence) for r in failing) - len(detail)
    if hidden > 0 and detail:
        if len(lines) + len(detail) + len(tail) >= MAX_LINES:
            detail = detail[:-1]
            hidden += 1
        detail.append(f"  ... {hidden} more evidence line(s) in report.json")
    return "\n".join((lines + detail + tail)[:MAX_LINES])


def redact_results(results: list[CheckResult]) -> list[CheckResult]:
    """Held-out reports keep check names and verdicts only (evidence and metrics can carry the params)."""
    return [CheckResult(r.name, r.passed, r.trusted, r.gating, [], {}, r.status) for r in results]


def write(run_dir: Path, meta: dict, results: list[CheckResult], outcome: str, errors: list[str] | None = None) -> str:
    text = format_report(meta, results, outcome, errors)
    (run_dir / "report.txt").write_text(text + "\n")
    payload = {"outcome": outcome, "errors": errors or [], "checks": [asdict(r) for r in results]}
    (run_dir / "report.json").write_text(json.dumps(payload, indent=2, default=str) + "\n")
    return text
