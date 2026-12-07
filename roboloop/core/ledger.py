"""Append-only JSONL ledger (shape from rah's runner, Apache-2.0; see LICENSES.md)."""
from __future__ import annotations

import fcntl
import json
import time
from pathlib import Path


def ledger_path(runs_dir: Path) -> Path:
    return runs_dir / "ledger.jsonl"


def append(runs_dir: Path, row: dict) -> dict:
    row = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), **row}
    runs_dir.mkdir(parents=True, exist_ok=True)
    with ledger_path(runs_dir).open("a", encoding="utf-8") as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        handle.write(json.dumps(row, sort_keys=True) + "\n")
    return row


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
