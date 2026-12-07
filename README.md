# Roboloop

Closed-loop development for ROS 2 robot software: a coding agent changes robot code, a
simulator runs it, a privileged evaluator scores it on dev and held-out scenarios, and every
result is tied to the exact code that produced it.

**Generic by design.** A domain-agnostic core (episode lifecycle, simulator backends, predicate-based
evaluator, scenario seeding, ledger, reports, agent CLI) with per-project **adapters** that supply
launch files, ground-truth extractors, task predicates and scenario randomizers. Any ROS 2 stack
(manipulation, mobile/Nav2, multi-robot, perception) should plug in.

Adapter #1 (validation case): APEX-MR, dual-arm LEGO assembly on ROS 2 Jazzy / MoveIt 2 /
Gazebo Harmonic (~/Developer/APEX-MR, ~/ros2_ws). A second, very different adapter proves generality.

- `plans/`: planning documents, one per angle, plus `SYNTHESIS.md`
- `reference/rah/`: snapshot of the robotics-agent-skills harness (Apache-2.0, upstream
  github.com/arpitg1304/robotics-agent-skills @ 8a39029) used as prior art

## Usage (MVP core)

```bash
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv && . .venv/bin/activate && pip install -e '.[test]'
roboloop doctor                                   # host + adapter sanity
roboloop run --adapter NAME [--scenario ID] [--repo NAME=PATH] [--note "what changed"]
roboloop verify --adapter NAME [--n 3] [--k 3]    # every dev scenario x n, k-of-n verdict
roboloop mutate --adapter NAME [--mutant NAME]    # seeded bad patches in scratch worktrees
roboloop rescore runs/<run>                       # re-score a recorded episode (deterministic)
roboloop ledger [--adapter NAME] [-n 20]
python -m pytest -q                               # core tests (uses ROS_DOMAIN_ID 10-19)
```

Exit codes: 0 pass, 1 robot/check failure, 2 infrastructure error. Each episode writes
`runs/<stamp>-<adapter>-<scenario>-<k>/` (`bag/`, `episode.json`, `report.txt`, `report.json`,
`logs/`, `inputs/`) and one row in `runs/ledger.jsonl`. Environment: `ROBOLOOP_DOMAIN_RANGE`
(default `100-139`), `ROBOLOOP_RUNS` (default `runs/`), `ROBOLOOP_ADAPTERS_PATH` (extra adapter dirs).
Interfaces: `roboloop/core/adapter_api.py`; rules for adapters: `docs/CONTRACT.md`.
