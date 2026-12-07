"""Generic checks (configured from the LaunchSpec/adapter data stored in episode.json) and outcome derivation.

Every check reads only the run directory (bag, episode.json, inputs/), so rescoring is deterministic
and works after scratch worktrees are gone. capture_inputs() snapshots what the drift checks need
at run time.
"""
from __future__ import annotations

import re
import subprocess
import traceback
from pathlib import Path
from typing import Any

import yaml

from .adapter_api import CheckResult, Evidence

STATUS_NAMES = {0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING", 4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
MISSING = "<missing>"


# ---------------------------------------------------------------- inputs captured at run time

def _git(repo: Path, *args: str, check: bool = True) -> str | None:
    proc = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True)
    if proc.returncode != 0:
        if check:
            raise RuntimeError(f"git {' '.join(args)} in {repo}: {proc.stderr.strip()}")
        return None
    return proc.stdout


def capture_inputs(adapter, repos: dict[str, Path], run_dir: Path) -> dict:
    """Snapshot protected files (baseline and current) and baseline diffs into run_dir/inputs/."""
    inputs = run_dir / "inputs"
    baseline = {str(Path(k).resolve()): v for k, v in (getattr(adapter, "baseline", None) or {}).items()}
    by_real = {str(Path(r).resolve()): Path(r).name for r in getattr(adapter, "repos", [])}
    protected_meta = []
    for prot in getattr(adapter, "protected", None) or []:
        real = str(Path(prot.repo).resolve())
        name = by_real.get(real, Path(prot.repo).name)
        commit = baseline.get(real)
        eff = Path(repos.get(name, prot.repo))
        for kind, text in (("baseline", _git(Path(real), "show", f"{commit}:{prot.path}", check=False) if commit else None),
                           ("current", (eff / prot.path).read_text(errors="replace") if (eff / prot.path).is_file() else None)):
            if text is not None:
                dest = inputs / kind / name / prot.path
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_text(text)
        protected_meta.append({"repo": name, "path": prot.path, "keys": prot.keys, "baseline": commit})
    diffs = {}
    for real, commit in baseline.items():
        name = by_real.get(real, Path(real).name)
        eff = Path(repos.get(name, real))
        diff = _git(eff, "diff", commit, check=False) or ""
        for path in (_git(eff, "ls-files", "--others", "--exclude-standard", check=False) or "").splitlines():
            diff += (subprocess.run(["git", "-C", str(eff), "diff", "--no-index", "/dev/null", path],
                                    capture_output=True, text=True).stdout)
        dest = inputs / "diffs" / f"{name}.diff"
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(diff)
        diffs[name] = str(dest.relative_to(run_dir))
    return {"protected": protected_meta, "diffs": diffs}


# ---------------------------------------------------------------- generic checks

def liveness(ep) -> CheckResult:
    launch = ep.meta.get("launch", {})
    t = ep.meta.get("timings", {})
    stall_s = float(launch.get("stall_s", 30.0))
    res = CheckResult("liveness", passed=True)
    if ep.meta.get("timed_out"):
        res.passed = False
        res.evidence.append(Evidence(t.get("t_end", 0.0), f"episode hit the {launch.get('timeout_s')}s timeout"))
    if ep.meta.get("stalled"):
        res.passed = False
        res.metrics["stalled"] = 1.0
        st = ep.meta.get("stall", {})
        res.evidence.append(Evidence(st.get("t", 0.0), f"live watchdog: no progress for {st.get('idle_s')}s"))
    topic, field = launch.get("progress_topic"), launch.get("progress_field")
    if topic and ep.meta.get("ready"):
        # Gaps are measured on the bag clock only (recorder receive times): between changes, and from
        # the last change to the last message on the topic (a publisher stuck on one value). A quiet
        # tail before the app exits by itself is shutdown, not a stall. Only when the episode was ended
        # by Roboloop (timeout/stall/kill) is the tail up to t_end (runner clock) counted too.
        t_ready = t.get("t_ready", 0.0)
        t_stop = t.get("t_app_exit")
        last_change, last_value, last_msg, count, max_gap, gap_at = t_ready, object(), None, 0, 0.0, t_ready
        for _, ts, msg in ep.messages([topic]):
            if t_stop is not None and ts > t_stop + 1.0:
                break  # settle window after the app exited (other publishers may still run)
            value = _field(msg, field) if field else None
            changed = field is None or value != last_value
            if ts <= t_ready:  # anchor on the last message before ready, don't measure
                last_change, last_value = ts, value
                continue
            last_msg = ts
            if changed:
                if ts - last_change > max_gap:
                    max_gap, gap_at = ts - last_change, last_change
                last_change, last_value = ts, value
                count += 1
        tail_end = last_msg
        app = (ep.meta.get("procs") or [{}])[0]
        if not app.get("exited_self") and t.get("t_end") is not None:
            tail_end = max(tail_end or 0.0, t["t_end"])
        if tail_end is not None and tail_end - last_change > max_gap:
            max_gap, gap_at = tail_end - last_change, last_change
        res.metrics.update(progress_changes=float(count), max_progress_gap_s=round(max_gap, 3))
        if max_gap > stall_s:
            res.passed = False
            res.metrics["stalled"] = 1.0
            what = f"{topic}.{field}" if field else topic
            res.evidence.append(Evidence(round(gap_at, 3), f"{what} did not change for {max_gap:.1f}s (stall_s={stall_s:g})"))
    return res


def _field(msg: Any, path: str) -> str:
    value = msg
    for part in path.split("."):
        value = getattr(value, part)
    if isinstance(value, (list, tuple, bytes, bytearray)):
        value = tuple(value)
    return repr(value)


def action_results(ep) -> CheckResult:
    topics = ep.meta.get("launch", {}).get("action_status_topics") or []
    res = CheckResult("action_results", passed=True)
    if not topics:
        res.status = "unverified"
        return res
    final: dict[tuple[str, bytes], tuple[float, int]] = {}
    for topic, ts, msg in ep.messages(topics):
        for st in msg.status_list:
            final[(topic, bytes(st.goal_info.goal_id.uuid))] = (ts, int(st.status))
    app = (ep.meta.get("procs") or [{}])[0]
    surfaced = bool(app.get("exited_self")) and app.get("exit_code") not in (None, 0)
    failed = [(k, v) for k, v in final.items() if v[1] in (5, 6)]
    res.metrics.update(goals=float(len(final)), failed_goals=float(len(failed)),
                       succeeded_goals=float(sum(1 for v in final.values() if v[1] == 4)))
    for (topic, uid), (ts, status) in sorted(failed, key=lambda kv: kv[1][0]):
        res.evidence.append(Evidence(round(ts, 3), f"{topic} goal {uid.hex()[:8]} {STATUS_NAMES[status]}"))
    if failed:
        if surfaced:
            res.evidence.append(Evidence(0.0, f"app exited {app.get('exit_code')}: failure surfaced"))
        else:
            res.passed = False
            res.evidence.append(Evidence(0.0, "app did not surface the failure (exited 0 or was killed)"))
    return res


def _dig(data: Any, dotted: str) -> Any:
    for part in dotted.split("."):
        if isinstance(data, dict) and part in data:
            data = data[part]
        elif isinstance(data, list) and part.isdigit() and int(part) < len(data):
            data = data[int(part)]
        else:
            return MISSING
    return data


def protected_drift(ep) -> CheckResult:
    res = CheckResult("protected_drift", passed=True)
    inputs = ep.run_dir / "inputs"
    entries = ep.meta.get("protected") or []
    for item in entries:
        base_f = inputs / "baseline" / item["repo"] / item["path"]
        cur_f = inputs / "current" / item["repo"] / item["path"]
        base = base_f.read_text() if base_f.is_file() else None
        cur = cur_f.read_text() if cur_f.is_file() else None
        label = f"{item['repo']}:{item['path']}"
        if base is None and item.get("baseline") is None:
            res.evidence.append(Evidence(0.0, f"{label}: no baseline commit, not checked"))
            continue
        if not item.get("keys"):
            if base != cur:
                res.passed = False
                res.evidence.append(Evidence(0.0, f"{label} changed vs baseline {str(item['baseline'])[:10]}"
                                             + (" (deleted)" if cur is None else "")))
            continue
        bdata = yaml.safe_load(base) if base else {}
        cdata = yaml.safe_load(cur) if cur else {}
        for key in item["keys"]:
            b, c = _dig(bdata, key), _dig(cdata, key)
            if b != c:
                res.passed = False
                res.evidence.append(Evidence(0.0, f"{label} {key}: {b!r} -> {c!r}"))
    res.metrics["protected_items"] = float(len(entries))
    if not entries:
        res.status = "unverified"
    return res


SWALLOW_PATTERNS = [
    (re.compile(r"catch\s*\(\s*\.\.\.\s*\)"), "catch(...)"),
    (re.compile(r"catch\s*\([^)]*\)\s*\{\s*\}"), "empty catch block"),
    (re.compile(r"^\s*except\s*:"), "bare except"),
    (re.compile(r"^\s*except\b[^:]*:\s*(pass|\.\.\.)\s*(#.*)?$"), "except: pass"),
    (re.compile(r"\(void\)\s*[\w:.>\-]+\s*\("), "ignored return value"),
]


def swallowed_errors(ep) -> CheckResult:
    res = CheckResult("swallowed_errors", passed=True, gating=False)
    hits = 0
    for repo, rel in sorted((ep.meta.get("diffs") or {}).items()):
        path = ep.run_dir / rel
        if not path.is_file():
            continue
        current, line_no, prev_added = "?", 0, ""
        for line in path.read_text(errors="replace").splitlines():
            if line.startswith("+++ "):
                current = line[6:] if line.startswith("+++ b/") else line[4:]
            elif line.startswith("@@"):
                m = re.search(r"\+(\d+)", line)
                line_no = int(m.group(1)) - 1 if m else 0
                prev_added = ""
            elif line.startswith("+"):
                line_no += 1
                text = line[1:]
                found = [label for rx, label in SWALLOW_PATTERNS if rx.search(text)]
                if text.strip() == "pass" and re.match(r"^\s*except\b", prev_added):
                    found.append("except: pass")
                for label in found[:1]:
                    hits += 1
                    res.evidence.append(Evidence(0.0, f"{repo}/{current}:{line_no}: {label}: {text.strip()[:80]}"))
                prev_added = text
            elif not line.startswith("-"):
                line_no += 1
                prev_added = ""
    res.passed = hits == 0
    res.metrics["patterns_added"] = float(hits)
    return res


GENERIC_CHECKS = [liveness, action_results, protected_drift, swallowed_errors]


# ---------------------------------------------------------------- scoring

def run_checks(ep, extra=()) -> tuple[list[CheckResult], list[str]]:
    """Run generic then adapter checks. A check that raises is an evaluator bug -> reported as error."""
    results, errors = [], []
    for check in [*GENERIC_CHECKS, *extra]:
        try:
            results.append(check(ep))
        except Exception:  # noqa: BLE001 - turned into infra_error by derive_outcome
            name = getattr(check, "__name__", repr(check))
            errors.append(f"check {name} raised: {traceback.format_exc(limit=3).strip().splitlines()[-1]}")
    return results, errors


def derive_outcome(meta: dict, results: list[CheckResult], errors: list[str] | None = None) -> str:
    if meta.get("infra_error") or errors:
        return "infra_error"
    if meta.get("build_failed"):
        return "check_failed:build"
    if not meta.get("ready"):
        return "not_ready"
    if meta.get("timed_out"):
        return "timeout"
    if meta.get("stalled") or any(r.name == "liveness" and r.metrics.get("stalled") for r in results):
        return "stalled"
    for r in results:
        if r.gating and r.trusted and not r.passed:
            return f"check_failed:{r.name}"
    return "pass"
