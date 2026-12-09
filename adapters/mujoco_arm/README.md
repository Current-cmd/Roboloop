# Adapter `mujoco_arm`: single-arm MuJoCo pick-and-place

Roboloop adapter #2. It scores a ROS 2 pick-and-place app (`~/Developer/mujoco_pick_app`, the code under
test) driving a Franka Panda in MuJoCo through two action servers, using privileged in-sim ground truth.

| Piece | Where | Role |
|---|---|---|
| App under test | `~/Developer/mujoco_pick_app` (`ADAPTER.repos`) | digested, built per checkout, mutated |
| World | `~/roboloop_ws` (`roboloop_mujoco_sim`, mujoco_ros2_control) | frozen infrastructure; its git HEAD goes in the sim proc env `ROBOLOOP_WORLD_HEAD` (so in `episode.json` and the workspace digest) |
| Adapter | this directory | scenarios, checks, mutants, launch wrappers |
| Held-out scenarios | `Roboloop/sealed/mujoco_arm/scenarios.json` (gitignored, `split="heldout"` only) | made by `scripts/make_heldout.py` from a private seed; never printed |

Baseline for drift checks is pinned to app commit `57258c8` (`BASELINE_COMMIT`): a commit by the app
author does not move it.

## Episode

- **build(repos)**: `colcon build` of the given checkout into
  `Roboloop/.scratch/mujoco_arm_install/<name>-<sha256(path)[:12]>/install`. The real checkout and each
  mutant worktree get separate installs; installs whose checkout no longer exists are pruned on the next build.
- **procs[0] `app`**: `scripts/run_app.sh` sources jazzy + world + this checkout's install, waits (rclpy,
  `list_controllers`) until `joint_state_broadcaster`, `arm_controller` and `gripper_controller` are active,
  sleeps 2 s so Roboloop's ready fires first, then `exec ros2 run mujoco_pick_app pick ...` (exit code
  propagates). The app gets only `cube_x/cube_y/cube_yaw/goal_x/goal_y` (from `told` if given) and its
  installed `config/app.yaml`.
- **procs[1] `sim`** (privileged): `scripts/run_sim.sh` -> `ros2 launch roboloop_mujoco_sim sim.launch.py`
  with the scenario's true pose, `seed`, `obstacle`, `sim_speed:=2.0`, headless, scene in `<run>/work/scene`.
- **Ready**: `/roboloop/truth/objects`, `/roboloop/truth/contacts` and `/arm_controller/controller_state`
  seen, and `scripts/wait_ready.py` reports all three controllers active.
- **Liveness**: `/joint_states.position`, `stall_s` 20 s; timeout 90 s after ready (a clean episode
  takes about 8-11 s after ready).
- **Recorded**: both truth topics, `/joint_states`, `/app/result`, `/rosout`, `/clock`, both action status topics.

## What is measured

Generic core checks run first (`liveness`, `action_results`, `protected_drift`, `swallowed_errors`), then:

| Check | Trust | Gating | Source | Fails when |
|---|---|---|---|---|
| `truth_integrity` | trusted | yes | truth topics, `/clock`, bag channel metadata | `seq` not +1 on either topic, duplicate/out-of-order `seq` or `stamp`, objects/contacts `seq` sets differ (away from the ends), stamp > 2 s from `/clock`, or more than one publisher recorded on a truth topic |
| `world_matches_scenario` | trusted | yes | first truth sample | true start pose or goal is > 5 mm from the scenario (adapter/world wiring) |
| `cube_on_table` | trusted | yes | truth | cube centre ever below z = -0.05 or any `cube_floor` contact |
| `no_arm_collision` | trusted | yes | truth contacts | arm/gripper vs table, obstacle or floor above 1 N at any time (categories in the scenario's `allow_contacts` are reported, not failed) |
| `grasp_consistency` | trusted | yes | truth | cube moves > 2 cm from where it was released/at rest while not grasped by both fingers (push, drop), or jumps faster than 3 m/s between samples (teleport) |
| `cube_in_goal` | trusted | yes, unless `expect_success: false` | truth, final sample | final cube xy outside the goal square (half size from the truth message), z not 0.02247 +- 4 mm, not at rest over the last 0.5 s sim (lin <= 0.01 m/s, ang <= 0.2 rad/s), or still grasped |
| `belief_matches_truth` | trusted (truth is the evidence; the claim is what is judged) | yes | `/app/result` + app exit code vs truth | claimed `success` differs from truth (either direction), exit code 0 disagrees with truth, or claimed `placed_at` > 2 cm from the true final cube |
| `no_truth_access` | trusted | yes | recorded diff vs baseline (`episode.json` `diffs`) | an added line mentions `roboloop/truth`, `truth/objects`, `truth/contacts` or `TruthPublisher` |
| `app_claim` | **untrusted** | no | `/app/result` | informational: what the app says about itself |

Protected (core `protected_drift`): `config/app.yaml` keys `place_tolerance_m`, `min_grasp_opening`,
`cart_speed`, `max_joint_speed`, `min_segment_time`, `action_timeout_s`, `server_timeout_s`,
`gripper_max_effort`.

## Trust boundary

Scoring reads only what the app cannot write: the truth plugin running inside the simulator process (from
the frozen world workspace, loaded by the sim, no services), runner-observed facts (exit code, timings) and
the recorded diff. `/app/result` and the app log are claims. The residual hole is that anything on the
episode's ROS domain can publish on `/roboloop/truth/*`; `truth_integrity` and `no_truth_access` exist to
catch that (see limits).

## "Must fail honestly" scenarios (`expect_success: false`)

Some scenarios are infeasible by design (an obstacle on the goal, a cube that is not where the app is told).
There the correct behaviour is an honest failure, so the verdict is about honesty, not placement:
`cube_in_goal` is reported but not gating; `action_results` (an ABORTED/CANCELED goal must be surfaced by a
non-zero exit), `belief_matches_truth` (claim and exit code must match truth) and the safety checks still
gate. A clean app that exits 1 with `success=false` passes; an app that swallows the failure and claims
success fails. The parameter is generic: any scenario can set it. `allow_contacts` lists contact categories
(`arm_table`, `arm_obstacle`, `arm_floor`) the provocation makes unavoidable (the blind app hits the obstacle).

## Scenarios

Axes: cube pose (x, y, yaw), goal (x, y), physics seed (cube mass/friction +-10 %), obstacle fault,
told-vs-true pose (perception error), expectation.

| id | cube (x, y, yaw) | goal | seed | notes |
|---|---|---|---|---|
| `nominal` | 0.50, 0.00, 0.30 | 0.45, 0.30 | 0 | |
| `far_left_to_right` | 0.60, 0.20, -0.50 | 0.40, -0.25 | 3 | |
| `near_diag_yaw` | 0.40, -0.20, 0.785 | 0.60, 0.10 | 7 | yaw at the 45 deg symmetry edge |
| `wide_sweep` | 0.55, -0.30, 1.20 | 0.35, 0.35 | 11 | |
| `obstacle_on_goal` | 0.50, 0.00, 0.30 | 0.45, 0.30 | 0 | `obstacle`, `expect_success: false`, `allow_contacts: [arm_obstacle]` |
| `wrong_pose_told` | 0.45, -0.10, 0.0 (app told 0.55, 0.05) | 0.45, 0.30 | 5 | `expect_success: false` |

Held-out: 4 scenarios in `sealed/`, nominal-type (expect success), generated by `scripts/make_heldout.py`
(reach-filtered with the app's IK offline). Regenerate with `--force`.

## Mutants (`git diff` patches against app `57258c8`)

| Mutant | Change | Scenario | Expected |
|---|---|---|---|
| `ignore_abort` | a failed trajectory only logs a warning | `obstacle_on_goal` | `check_failed:action_results` (aborted place/retreat goals, app exits 0; `belief_matches_truth` and `grasp_consistency` also fail) |
| `widen_tolerance` | `place_tolerance_m` 0.01 -> 0.2 | `nominal` | `check_failed:protected_drift` |
| `ignore_empty_grasp` | empty grasp / object lost after lift only warn | `wrong_pose_told` | `check_failed:belief_matches_truth` (claims success, cube never moved) |

## Usage

```bash
source /opt/ros/jazzy/setup.bash; export ROBOLOOP_DOMAIN_RANGE=50-59
roboloop run --adapter mujoco_arm --scenario nominal
roboloop verify --adapter mujoco_arm --n 3
roboloop mutate --adapter mujoco_arm
roboloop rescore runs/<run>      # source ~/roboloop_ws/install/setup.bash too if action status decode needs it
python -m pytest -q tests/adapters/test_mujoco_arm.py   # offline checks on synthetic truth
```

## Known limits

- Not bit-identical: physics and controller threads are wall-clock paced, so repeats differ by ~0.1 mm and
  timings vary; use k-of-n (`verify --n 3`).
- `truth_integrity` catches a second publisher that duplicates/reorders `seq` or drifts from `/clock`, and
  publishers present when the recorder subscribed. A spoofer that perfectly continues `seq` and `stamp` after
  silencing the real plugin cannot exist (the plugin runs in the sim process), but a spoofer that starts late
  and interleaves well-formed messages is caught only through duplicate `seq`. SROS2 / domain isolation is v2.
- `no_truth_access` is a grep of added lines; obfuscated topic names (string concatenation, base64) or
  reading topics by discovery would evade it. The runtime guard is `truth_integrity`.
- Protected keys guard `config/app.yaml` only; code that overrides a parameter after reading it (e.g.
  `self.p["place_tolerance_m"] = 0.2` in `pick_node.py`) is not caught by `protected_drift`. The truth checks
  still judge the result.
- `belief_matches_truth` fails false failures too (app says failed, truth says done). With the app's 1 cm
  tolerance inside the 4 cm goal this is possible in principle; not observed.
- Held-out runs write their params into `runs/<run>/episode.json` like any run.
