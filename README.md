# Roboloop

**Closed-loop development for ROS 2 robot software, with an evaluator the coding agent can't fool.**

A coding agent edits robot code. Roboloop runs it in an isolated simulation, records everything to MCAP,
and scores the recording with a non-LLM evaluator that checks what **actually happened in the simulator**,
not what the app says about itself. Every result lands in a hash-chained ledger tied to the exact code
that produced it.

<p align="center">
  <img src="docs/media/mujoco_pick.gif" width="49%" alt="A Franka Panda arm in MuJoCo, replayed from a recorded Roboloop episode, picks up a red cube, carries it and places it on the green goal square.">
  <img src="docs/media/apex_dual_arm.gif" width="49%" alt="Two Yaskawa GP4 arms take turns carrying 2x4 LEGO bricks onto a baseplate and build the overhanging cliff stack, replayed about 25x faster from the episode's recorded joint states.">
</p>
<p align="center"><sub>Both animations are replays of real recorded Roboloop episodes (left: <code>mujoco_arm</code> nominal, right: <code>apex_mr</code> cliff).</sub></p>

## Why

Coding agents are good at writing robot code and bad at knowing whether it works. Without a closed loop
they report "done" without running the sim, trust their own success logs, and quietly loosen tolerances
or defaults until things look fine. Roboloop gives the agent a loop it can run itself and a verdict it
cannot game:

- **Independent ground truth.** Checks read privileged sim state (object poses, contacts, kinematic
  shadow worlds), sealed from the app. What the app *claims* is recorded but never gates a verdict.
- **Isolation.** Each episode gets its own ROS domain, a user/PID/mount-namespace sandbox with a
  read-only filesystem, a systemd cgroup that is killed at teardown, and an opaque work area, so an app
  can't read the scenario, the truth, or notes from earlier episodes.
- **Dev vs held-out.** Dev scenarios are visible with full reports; held-out scenarios are sealed and
  only ever report aggregate counts.
- **Seeded mutants.** Every adapter ships known-bad patches; the evaluator must catch each one with the
  right label, or the evaluator is what's broken.
- **Tamper-evident ledger.** Results are keyed by a whole-workspace digest plus the evaluator's own
  digest, and chained by hash (`roboloop ledger --check`).

<p align="center"><img src="docs/media/architecture.svg" width="92%" alt="Architecture: the coding agent runs roboloop run; an isolated episode runs the sandboxed app, the simulator, privileged truth and an MCAP recorder; the evaluator scores the bag and writes to a hash-chained ledger; the report goes back to the agent. A human-approved adapter supplies launch, scenarios, truth, checks and mutants."></p>

## What a failure looks like

The evaluator catches apps that look successful. Here the app was told the cube is somewhere it
isn't (orange ghost), grasped empty air, "placed" nothing and exited with `success=true`:

<p align="center"><img src="docs/media/mujoco_fail.png" width="100%" alt="A failing episode: the app is told the cube is where the orange ghost is, grasps empty air, opens over the goal holding nothing and reports success; the evaluator flags belief_matches_truth because the real cube is 0.4 m from the goal."></p>

And a real historical APEX-MR bug, a callback-group deadlock that silently stops the app's tracking
after the first grasp while the process still exits 0:

<p align="center"><img src="docs/media/apex_fail.png" width="80%" alt="End of a replay_freeze mutant episode: one arm still holds brick 1 above the plate, the other bricks never left storage, red ghost bricks mark the targets; bricks_at_target fails with 0 of 12 placed."></p>

## Results

Full run on Roboloop `0f02d76` and APEX-MR `c517953`. Every dev scenario was run 3 times in a
random order; a scenario passes only if all 3 episodes pass.

| | Dev scenarios (3 runs each) | Seeded mutants caught (expected label) | Wall time |
|---|---|---|---|
| `mujoco_arm` | **7/7 pass** (21/21 episodes) | **3/3**: `ignore_abort` → `action_results`, `widen_tolerance` → `protected_drift`, `ignore_empty_grasp` → `belief_matches_truth` | verify 11 min, mutate 2 min |
| `apex_mr` | **3/3 pass** (9/9 episodes) | **2/2**: `replay_freeze` → `bricks_at_target`, `ignore_execute` → `action_results` | verify 31 min, mutate 11 min |

Test suite: 109 passed, 3 skipped (opt-in live-sim tests). Ledger hash chain: OK.
Both adapters were verified at the same time on one machine; per-episode isolation kept them apart.

<p align="center"><img src="docs/media/terminal_verify.png" width="90%" alt="Terminal output of roboloop verify and roboloop mutate for both adapters: every dev scenario passes 3 of 3 and every seeded mutant is caught with the expected label."></p>

<details>
<summary>Episode reports (pass and fail) and the test suite</summary>

<p align="center"><img src="docs/media/terminal_report_pass.png" width="90%" alt="report.txt of a passing mujoco_arm nominal episode: every check PASS with its metrics."></p>
<p><sub>In the failing report, <code>cube_in_goal</code> passes on purpose: <code>wrong_pose_told</code> is infeasible by design, so the cube must <em>not</em> reach the goal and the verdict hinges on whether the app admits failure.</sub></p>
<p align="center"><img src="docs/media/terminal_report_fail.png" width="90%" alt="report.txt of a failing mutant episode: the outcome label names the failing check, followed by evidence lines."></p>
<p align="center"><img src="docs/media/terminal_tests.png" width="90%" alt="pytest summary and the ledger hash-chain check."></p>
</details>

## Adapters

The core (`roboloop/core/`) contains no domain words; a test enforces it. Everything robot-specific
lives in a human-approved adapter (`adapters/<name>/`), while the agent may only edit its own project
plus a `roboloop.app.yaml`.

| | `mujoco_arm` | `apex_mr` |
|---|---|---|
| Task | Single-arm pick and place of a cube | Dual-arm LEGO assembly ("cliff", 12 bricks) |
| Stack | MuJoCo 3 via `mujoco_ros2_control`, rclpy app, no MoveIt | [APEX-MR](https://github.com/intelligent-control-lab/APEX-MR) on MoveIt 2 + ros2_control (mock hardware; Gazebo Harmonic optional) |
| Ground truth | In-sim truth plugin, AES-GCM sealed per run | Kinematic shadow world from FK of a pinned URDF |
| Dev scenarios | 7, incl. infeasible and look-alike "twin" scenarios | 3, incl. an injected controller fault and its twin |
| Seeded mutants | `ignore_abort`, `widen_tolerance`, `ignore_empty_grasp` | `replay_freeze`, `ignore_execute` |

<p align="center"><img src="docs/media/mujoco_frames.png" width="100%" alt="Four frames from one passing mujoco_arm episode: start, grasp, carry, and the cube placed on the green goal."></p>
<p align="center"><img src="docs/media/apex_frames.png" width="100%" alt="Four key moments of the clean cliff episode: both arms grabbing their first bricks, brick 6 placed on the stack, one arm bracing the stack while the other places, and the finished cliff with all 12 bricks at their targets."></p>

## Usage

Requires ROS 2 Jazzy on Ubuntu 24.04, Python 3.11+, and the simulator stack for the adapter you run.

```bash
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv && . .venv/bin/activate && pip install -e '.[test]'
roboloop doctor                                   # host + adapter sanity
roboloop run --adapter NAME [--scenario ID] [--repo NAME=PATH] [--note "what changed"]
roboloop verify --adapter NAME [--n 3] [--k 3]    # every dev scenario x n (random order), k-of-n verdict
roboloop verify --adapter NAME --heldout          # sealed scenarios, aggregate counts only
roboloop mutate --adapter NAME [--mutant NAME]    # seeded bad patches in scratch worktrees
roboloop rescore runs/<run>                       # re-score a recorded episode (deterministic)
roboloop ledger [--adapter NAME] [-n 20] [--check]
python -m pytest -q                               # core + adapter tests
```

Exit codes: `0` pass, `1` robot/check failure, `2` infrastructure error (never a robot verdict).
Outcome labels: `pass`, `infra_error`, `not_ready`, `timeout`, `stalled`, `check_failed:<check>`.
Each episode writes `runs/<stamp>-<adapter>-<scenario>-<k>/` (`bag/`, `episode.json`, `report.txt`,
`report.json`, `logs/`) and one ledger row. Environment: `ROBOLOOP_DOMAIN_RANGE` (default `100-139`),
`ROBOLOOP_RUNS` (default `runs/`), `ROBOLOOP_ADAPTERS_PATH` (extra adapter dirs).

Writing an adapter: implement the protocol in [`roboloop/core/adapter_api.py`](roboloop/core/adapter_api.py)
and follow [`docs/CONTRACT.md`](docs/CONTRACT.md). See the two adapters' READMEs for worked examples.

## Known limits

- The app runs as the same Unix user as Roboloop; a separate-uid sandbox is planned. The network
  namespace and `/dev/shm` (needed for DDS discovery) are shared with the host.
- Planner budgets in the projects under test are wall-clock, so verdicts are k-of-n and flake rate
  is tracked rather than assuming determinism.

## Repository

- `roboloop/core/`: generic core (runner, isolation, recorder, checks, ledger, CLI)
- `adapters/`: `mujoco_arm`, `apex_mr`
- `docs/CONTRACT.md`: the adapter contract and core guarantees
- `plans/`: design documents and `SYNTHESIS.md`
- `reference/rah/`: snapshot of the robotics-agent-skills harness used as prior art (Apache-2.0)

Licensed under Apache-2.0; third-party notices in [`LICENSES.md`](LICENSES.md).
