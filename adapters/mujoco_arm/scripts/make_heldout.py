"""Generate the sealed held-out scenarios for adapters/mujoco_arm (run once by a human or the adapter owner).

Writes Roboloop/sealed/mujoco_arm/scenarios.json (gitignored) from a private random seed and prints only
the count and path, never the contents. Feasibility is checked offline with the app's own IK
(top-down grasp/place poses reachable), the same filter the dev scenarios passed.

    python3 adapters/mujoco_arm/scripts/make_heldout.py [--n 4] [--force]
"""
import argparse
import json
import math
import os
import random
import secrets
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "sealed" / "mujoco_arm" / "scenarios.json"
APP = Path(os.environ.get("ROBOLOOP_MUJOCO_APP", Path.home() / "Developer" / "mujoco_pick_app"))
HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]


def reachable(K, cx, cy, yaw, gx, gy) -> bool:
    y = (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4
    R = K.top_down_rotation(y)
    q = HOME
    for p in [(cx, cy, 0.15), (cx, cy, 0.025), (cx, cy, 0.15), (gx, gy, 0.15), (gx, gy, 0.027)]:
        q, ok, _, _ = K.ik(p, R, q, q_rest=HOME)
        if not ok:
            return False
    return True


def sample_xy(rng):
    while True:
        r, a = rng.uniform(0.38, 0.68), rng.uniform(-0.75, 0.75)
        x, y = r * math.cos(a), r * math.sin(a)
        if 0.25 <= x <= 0.85 and abs(y) <= 0.45:
            return round(x, 3), round(y, 3)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=4)
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args()
    if OUT.exists() and not args.force:
        print(f"{OUT} exists (use --force to regenerate)")
        return 1
    sys.path.insert(0, str(APP))
    from mujoco_pick_app import kinematics as K  # noqa: E402  (offline feasibility filter only)
    seed = secrets.randbits(63)
    rng = random.Random(seed)
    out = []
    while len(out) < args.n:
        cx, cy = sample_xy(rng)
        gx, gy = sample_xy(rng)
        if math.dist((cx, cy), (gx, gy)) < 0.18:
            continue
        yaw = round(rng.uniform(-math.pi, math.pi), 3)
        if not reachable(K, cx, cy, yaw, gx, gy):
            continue
        out.append({"id": f"heldout-{len(out) + 1}", "seed": rng.randint(1, 1000),
                    "params": {"cube_x": cx, "cube_y": cy, "cube_yaw": yaw, "goal_x": gx, "goal_y": gy}})
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({"_private_seed": seed, "scenarios": out}, indent=1) + "\n")
    os.chmod(OUT, 0o600)
    print(f"wrote {len(out)} held-out scenarios to {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
