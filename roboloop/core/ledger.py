"""Append-only JSONL ledger (shape from rah's runner, Apache-2.0; see LICENSES.md).

Tamper evidence: every row carries `prev`, the sha256 of the previous line, so editing or deleting a row
in the middle breaks the chain (`roboloop ledger --check`). It does not stop a same-uid writer from
rewriting the whole chain or truncating its tail (separate-uid isolation is M3)."""
from __future__ import annotations

import fcntl
import hashlib
import json
import time
from pathlib import Path


def ledger_path(runs_dir: Path) -> Path:
    return runs_dir / "ledger.jsonl"


def append(runs_dir: Path, row: dict) -> dict:
    row = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), **row}
    runs_dir.mkdir(parents=True, exist_ok=True)
    with ledger_path(runs_dir).open("a+b") as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        row["prev"] = line_hash(_last_line(handle))
        handle.seek(0, 2)
        handle.write((json.dumps(row, sort_keys=True) + "\n").encode())
    return row


def line_hash(line: bytes | None) -> str:
    return hashlib.sha256(line).hexdigest() if line else GENESIS


GENESIS = "0" * 64


def _last_line(handle) -> bytes | None:
    handle.seek(0, 2)
    size = handle.tell()
    block, data = 4096, b""
    pos = size
    while pos > 0:
        step = min(block, pos)
        pos -= step
        handle.seek(pos)
        data = handle.read(step) + data
        if data.rstrip(b"\n").count(b"\n") >= 1:
            break
    lines = [ln for ln in data.split(b"\n") if ln.strip()]
    return lines[-1] if lines else None


def check_chain(runs_dir: Path) -> tuple[int, int, list[str]]:
    """(chained rows, legacy unchained rows before the chain, problems)."""
    path = ledger_path(runs_dir)
    if not path.exists():
        return 0, 0, []
    chained, legacy, problems, prev = 0, 0, [], None
    for no, line in enumerate(path.read_bytes().split(b"\n"), 1):
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            row = None
        if not isinstance(row, dict) or "prev" not in row:
            if chained:
                problems.append(f"line {no}: unchained or malformed row after the chain started")
            else:
                legacy += 1
            prev = line
            continue
        if row["prev"] != line_hash(prev):
            problems.append(f"line {no}: prev hash does not match line {no - 1} (edited, inserted or deleted rows)")
        chained += 1
        prev = line
    return chained, legacy, problems


def read(runs_dir: Path, adapter: str | None = None, n: int | None = None) -> list[dict]:
    path = ledger_path(runs_dir)
    if not path.exists():
        return []
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            continue
        if adapter is None or row.get("adapter") == adapter:
            rows.append(row)
    return rows[-n:] if n else rows


def format_rows(rows: list[dict]) -> str:
    lines = [f"{'time':<19}  {'kind':<8} {'adapter':<12} {'scenario':<14} {'digest':<16}  outcome  note"]
    for r in rows:
        lines.append(f"{r.get('time', ''):<19}  {r.get('kind', ''):<8} {r.get('adapter', ''):<12} "
                     f"{str(r.get('scenario', '')):<14} {r.get('workspace_digest', ''):<16}  "
                     f"{r.get('outcome', '')}  {r.get('note', '')}".rstrip())
    return "\n".join(lines)
