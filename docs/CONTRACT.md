# Roboloop build contract (for every agent working on the MVP)

Source of truth for interfaces: `roboloop/core/adapter_api.py`. Design: `plans/SYNTHESIS.md`.
Plan being executed: MVP week 1 (core + 2 adapters, 4 mutants caught).

## Layout and ownership

| Path | Owner |
|---|---|
| `roboloop/core/` (except `adapter_api.py`), `tests/`, `pyproject.toml`, `LICENSES.md` | Core builder |
| `roboloop/core/adapter_api.py`, this file | Orchestrator (ask before changing; additive changes OK, note them below) |
| `adapters/apex_mr/` | APEX-MR adapter builder |
| `adapters/mujoco_arm/` | MuJoCo adapter builder |
| `~/Developer/APEX-MR` branch `roboloop-hooks` | APEX-MR hooks builder |
| `~/roboloop_ws/`, `~/Developer/mujoco_pick_app/` | MuJoCo infra builder |
| `runs/` | written only by the `roboloop` CLI |
| `sealed/` | held-out scenarios, never read by author agents (empty in MVP) |

Never edit files you don't own. Don't touch `~/ros2_ws/src/Robot_Digital_Twin` or APEX-MR's
uncommitted `docker/` changes. No `sudo`, no apt installs: if something needs root, stop and report it.

## Environment

- Python: `Roboloop/.venv` made with `python3 -m venv --system-site-packages .venv` (so `rclpy`,
  `rosbag2_py` from `/opt/ros/jazzy` work). Always `source /opt/ros/jazzy/setup.bash` first.
- ROS isolation: every agent uses its own `ROS_DOMAIN_ID` range (given in its brief) and
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. The runner leases ids from the range in `ROBOLOOP_DOMAIN_RANGE` (e.g. `40-49`).
- Long commands (builds, sim runs) run in the background or with long timeouts; kill everything
  you start (process groups) before you finish.

## CLI (core builder implements; adapters rely on it)

```
roboloop run    --adapter NAME [--scenario ID] [--repo NAME=PATH] [--note TEXT]   # one episode
roboloop verify --adapter NAME [--n 3]           # every dev scenario x n, k-of-n verdict
roboloop mutate --adapter NAME [--mutant NAME]   # applies each patch in a scratch worktree, runs, expects label
roboloop rescore RUN_DIR                         # re-run checks on a recorded episode (must be deterministic)
roboloop ledger [--adapter NAME] [-n 20]
roboloop doctor
```
Exit codes: 0 pass, 1 robot/check failure, 2 infrastructure error.

## Run directory

`runs/<YYYYmmdd-HHMMSS>-<adapter>-<scenario>-<k>/` holds `bag/` (MCAP), `episode.json`
(scenario, digest, domain id, timings, proc exit codes, outcome), `report.json`, `report.txt`
(≤ 40 lines), `logs/<proc>.log`. Ledger: `runs/ledger.jsonl`, one row per episode and one per
verify/mutate aggregate: time, kind, adapter, scenario, split, workspace_digest,
evaluator_digest, note, outcome, checks `{name: passed}`.

## Generic checks (core, configured from LaunchSpec / Adapter)

`liveness` (stall watchdog + ended before timeout), `action_results` (no ABORTED/CANCELED goal
on listed action status topics unless the app exited non-zero, i.e. surfaced it),
`protected_drift` (Protected files/keys vs baseline commit), `swallowed_errors` (diff vs baseline
adds `catch(...)`/`except: pass`/ignored return patterns; non-gating warning).

## Change log for adapter_api.py
- v1 (orchestrator): initial.
