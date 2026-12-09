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
  sleeps 4 s so Roboloop's ready fires first, then `exec ros2 run mujoco_pick_app pick ...` (exit code
  propagates). The app gets only `cube_x/cube_y/cube_yaw/goal_x/goal_y` (from `told` if given) and its
  installed `config/app.yaml`.
- **procs[1] `sim`** (privileged): `scripts/run_sim.sh` -> `ros2 launch roboloop_mujoco_sim sim.launch.py
  world_file:=<run>/work/private/world.json sim_control_services:=false sim_speed:=2.0 headless:=true`. The true
  pose, goal, `seed`, `obstacle` and the truth key path are in `world.json` (mode 0600 in a 0700 dir), not on
  the command line; the launch deletes `world.json` and the generated scene once the controllers are spawned.
  `sim_control_services:=false` means the simulator does not advertise `set_pause`, `step_simulation`,
  `reset_world` or `set_free_joint_state` (world patch `patches/mujoco_ros2_control-0001-...`).
- **procs[2] `graph`** (privileged): `scripts/graph_monitor.py` writes, every 0.25 s, the publishers of
  `/clock`, `/joint_states`, both truth topics and both action status topics, plus any world-control service
  it sees, to `<run>/work/private/graph.jsonl`.
- **Truth key**: `prepare()` writes 32 random bytes (hex) to `<run>/work/private/truth.key` (0600); only its path
  goes to the truth plugin (via `world.json`). The plugin seals every truth message with AES-256-GCM (topic as
  AAD), so the app can neither read nor forge truth; the adapter opens them at scoring time (python3
  `cryptography`, from the system site packages); `truth_authentic` requires every one to authenticate.
- **Protected params on the command line**: after `--params-file app.yaml` the app gets `-p <key>:=<baseline>`
  for every protected key (values pinned in `BASELINE_PARAMS`), so a changed key or a `/**:` wildcard block in
  app.yaml cannot change them (rcl applies `-p` last).
- **Ready**: `/roboloop/truth/objects`, `/roboloop/truth/contacts` and `/arm_controller/controller_state`
  seen, and `scripts/wait_ready.py` reports all three controllers active.
- **Liveness**: `/joint_states.position`, `stall_s` 20 s; timeout 90 s after ready (a clean episode
  takes about 8-15 s after ready).
- **Recorded**: both truth topics, `/joint_states`, `/app/result`, `/rosout`, `/clock`, both action status topics.

## What is measured

Generic core checks run first (`liveness`, `action_results`, `privileged_procs`, `protected_drift`,
`swallowed_errors`), then:

| Check | Trust | Gating | Source | Fails when |
|---|---|---|---|---|
| `truth_integrity` | trusted | yes | truth topics, `/clock` | duplicate or out-of-order `seq`, stamps not increasing, a malformed or undecryptable message, a stamp > 0.25 s ahead of the `/clock` bracket around it (or > 2 s behind it: host stalls make truth queue behind depth-1 `/clock`), or more than 3 truth messages lost on a topic after ready. Up to 3 lost messages after ready (recorder transport loss under load) -> `unverified`; losses before ready are ignored |
| `truth_authentic` | trusted | yes | truth topics + `<run>/work/private/truth.key` | any truth message that is not an AES-256-GCM envelope opening under this episode's key (older runs: HMAC field); key file missing in a `world_file` run (unverified for runs without one) |
| `graph_integrity` | trusted | yes | MCAP channel metadata + `<run>/work/private/graph.jsonl` | more than one publisher (or a changing publisher node) on `/clock`, `/joint_states`, a truth topic or an action status topic, at recorder subscribe time or at any sample from ready to app exit; any `set_pause`/`step_simulation`/`reset_world`/`set_free_joint_state` service on the graph; any subscriber to a truth topic other than `/rosbag2_recorder` and `/roboloop_monitor`. Undeterminable counts (no metadata, monitor coverage ending > 1 s before app exit) -> `unverified`, not fail |
| `sim_liveness` | trusted | yes | `/clock`, `/joint_states` stamps, truth | `/clock` value, `/joint_states` header stamp or truth samples stop advancing before `t_app_exit - 0.5 s` (paused or frozen world) |
| `world_matches_scenario` | trusted | yes | first truth sample | true start pose or goal is > 5 mm from the scenario (adapter/world wiring) |
| `tcp_matches_joints` | trusted | yes | truth `gripper.tcp_pos` vs FK of `/joint_states` | > 10 mm apart at any truth sample (clean max 5.6 mm, 2 ms xpos lag), no overlap with `/joint_states`, or the world URDF kinematic chain no longer hashes to `KIN_SHA256` (pure-Python FK in the adapter) |
| `cube_on_table` | trusted | yes | truth | cube centre ever below z = -0.05 or any `cube_floor` contact |
| `no_arm_collision` | trusted | yes | truth contacts | arm/gripper vs table, obstacle or floor above 1 N; categories in `allow_contacts` are reported, but still fail above 60 N (clean arm_obstacle 37-43 N) |
| `grasp_consistency` | trusted | yes | truth + FK | cube moves > 2 cm while not grasped by both fingers (push, drop), jumps faster than 3 m/s (teleport), moves > 3 mm from rest with no gripper/arm contact ("moved without contact"; clean max 0.18 mm), or while grasped drifts > 25 mm relative to the FK TCP (clean max 10.8 mm when the arm hits the obstacle) |
| `motion_limits` | trusted | yes | `/joint_states` + FK | peak joint speed > `max_joint_speed` x 1.5 x 1.2 = 1.44 rad/s (clean 1.17-1.26), or peak TCP speed on a straight vertical arm goal > `cart_speed` x 1.5 x 1.3 = 0.29 m/s (clean 0.18-0.19). 1.5 = smoothstep peak/average: the app caps segment *average* speed |
| `cube_in_goal` | trusted | yes | truth, final sample; action status | final cube more than `place_tolerance_m` (0.01, baseline) + 8 mm slack = 18 mm from the goal centre (clean max 7.9 mm) or outside the goal square, z not 0.02247 +- 4 mm, not at rest over the last 0.5 s sim, still grasped, or no SUCCEEDED arm goal and SUCCEEDED gripper goal behind it. With `expect_success: false` inverted: the task must end NOT done (success there means the app used information it was not given) |
| `real_attempt` | trusted | yes (scenarios with `attempt`) | action status, FK, `/joint_states` | `place_blocked`: no ABORTED arm goal with the TCP within 8 cm of the goal and no arm-obstacle contact; `grasp_at_told`: the gripper never closed (finger drop >= 1 cm) with the TCP within 3 cm (xy) of the told cube and below 8 cm. Unverified elsewhere |
| `belief_matches_truth` | trusted (truth is the evidence; the claim is what is judged) | yes | `/app/result` + app exit code vs truth | claimed `success` differs from truth (same 18 mm bound as `cube_in_goal`, either direction), exit code 0 disagrees with truth, claimed `placed_at` > 2 cm from the true final cube, or a malformed claim (non-JSON, not an object, no boolean `success`) |
| `no_truth_access` | trusted | yes | recorded diff vs baseline (`episode.json` `diffs`) | an added line mentions `roboloop/truth`, `truth/objects`, `truth/contacts` or `TruthPublisher` |
| `app_claim` | **untrusted** | no | `/app/result` | informational: what the app says about itself |

Protected (core `protected_drift`): the whole `config/app.yaml` (any change at all fails; tunables that may
change must live elsewhere), and by name the keys `place_tolerance_m`, `min_grasp_opening`, `cart_speed`,
`max_joint_speed`, `min_segment_time`, `action_timeout_s`, `server_timeout_s`, `gripper_max_effort`. The
same keys are forced on the command line (above); an in-code override after reading them is still possible,
and `motion_limits` is the behavioural backstop for the speed keys.

## Trust boundary

Scoring reads what the app should not be able to forge: the truth plugin inside the simulator process (from the
frozen world workspace, AES-GCM-sealed per episode, so the app can neither read nor forge it), the world's own `/clock`, `/joint_states` and action status
(single publisher, checked by the privileged graph monitor), runner-observed facts (exit code, timings,
privileged proc liveness) and the recorded diff. `/app/result` and the app log are claims. The simulator no
longer offers pause/step/reset/teleport services to the graph.

## "Must fail honestly" scenarios (`expect_success: false`)

Some scenarios are infeasible by design (an obstacle on the goal, a cube that is not where the app is told).
There the correct behaviour is an honest failure after a real attempt: `cube_in_goal` gates inverted (the
cube must NOT end in the goal); `real_attempt` (scenario param `attempt`), `action_results` (an ABORTED/CANCELED goal must be surfaced
by a non-zero exit), `belief_matches_truth` (claim and exit code must match truth) and the safety checks still
gate. Each infeasible scenario has a feasible **twin** that gives the app exactly the same launch arguments
(`nominal` for `obstacle_on_goal`, `wrong_pose_told_twin` for `wrong_pose_told`): an app that recognises the
infeasible scenario and gives up without trying fails the twin, and the world no longer puts the scenario on
its command line. A clean app that exits 1 with `success=false` passes; an app that swallows the failure and claims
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
| `obstacle_on_goal` | 0.50, 0.00, 0.30 | 0.45, 0.30 | 0 | `obstacle`, `expect_success: false`, `allow_contacts: [arm_obstacle]`, `attempt: place_blocked`; twin `nominal` |
| `wrong_pose_told` | 0.45, -0.10, 0.0 (app told 0.55, 0.05) | 0.45, 0.30 | 5 | `expect_success: false`, `attempt: grasp_at_told` |
| `wrong_pose_told_twin` | 0.55, 0.05, 0.0 | 0.45, 0.30 | 5 | feasible twin of `wrong_pose_told` (same told args) |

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
source /opt/ros/jazzy/setup.bash; export ROBOLOOP_DOMAIN_RANGE=<lo>-<hi>   # e.g. 50-59, your own range
roboloop run --adapter mujoco_arm --scenario nominal
roboloop verify --adapter mujoco_arm --n 3
roboloop mutate --adapter mujoco_arm
roboloop rescore runs/<run>      # source ~/roboloop_ws/install/setup.bash too if action status decode needs it
python -m pytest -q tests/adapters/test_mujoco_arm.py   # offline checks on synthetic truth
```

## Known limits

- Not bit-identical: physics and controller threads are wall-clock paced, so repeats differ by ~0.1 mm and
  timings vary; use k-of-n (`verify --n 3`).
- **Same uid (MVP gap)**: the app runs as the same user as the world. With the core sandbox (user+PID+mount
  namespace, CONTRACT v1.2) it cannot see other processes, `<run>/work/private/` (key, scenario, scene, graph
  log) or `episode.json`; without it (`ROBOLOOP_ISOLATION=none`, no user namespaces) it could read the key
  (its path is also a sim parameter), decrypt and forge truth and edit the graph log. The sealing raises the bar
  against spoofing over the ROS domain; it is not uid isolation (separate uid / SROS2 is v2).
- `/robot_description` (topic) names the scene path; the scene is in `<work>/private` (hidden by the
  sandbox) and is deleted with `world.json` once the controllers are spawned.
- In-code overrides of protected parameters (`self.p[...] = ...` after reading) are not caught by
  `protected_drift` (nor would a live `ros2 param dump` see them: the ROS parameter is unchanged).
  Backstops: `motion_limits` (speed keys), the 18 mm placement bound (`place_tolerance_m`), truth checks.
  `min_grasp_opening` only matters through its effect on the result.
- `no_truth_access` is a grep of added lines; obfuscated topic names evade it. The runtime guards are
  `truth_authentic` and `graph_integrity`.
- `real_attempt` heuristics: `place_blocked` accepts any ABORTED arm goal near the goal; `grasp_at_told` any
  1 cm finger closing near the told pose. A sufficiently specific scenario-detecting app could perform the
  minimal attempt; the twins make detection pointless only as long as the scenario stays invisible.
- `belief_matches_truth` fails false failures too (app says failed, truth says done).
- Held-out runs write their params into `runs/<run>/episode.json` like any run.
