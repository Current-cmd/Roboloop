"""Slow ready probe: logs each start, takes ~1 s, succeeds on the third call."""
import os
import sys
import time

log = sys.argv[1]
with open(log, "a") as f:
    f.write(f"start {time.monotonic():.3f} {os.environ.get('ROBOLOOP_READY_REMAINING_S')}\n")
time.sleep(1.0)
n = sum(1 for line in open(log) if line.startswith("start"))
with open(log, "a") as f:
    f.write(f"end {time.monotonic():.3f}\n")
sys.exit(0 if n >= 3 else 1)
