# APEX-MR adapter (tier T1)

T1 means mock ros2_control (`mock_components/GenericSystem`) plus a replay of a frozen cliff ADG. The
evaluator scores each recorded episode against a kinematic **shadow world** it computes itself from
`/joint_states`. Everything lego_node says about itself is a **claim**: planning-scene attach/detach,
brick teleports and its exit code.

```
roboloop run    --adapter apex_mr --scenario cliff
roboloop verify --adapter apex_mr --n 3
roboloop mutate --adapter apex_mr
```
`ROBOLOOP_DOMAIN_RANGE` selects the ROS domains. Source `/opt/ros/jazzy/setup.bash` and then
`~/ros2_ws/install/setup.bash` first.

## Processes (one episode)

| proc | what | privileged |
|---|---|---|
| `app` | `scripts/run_app.py -- ros2 launch <adapter>/scripts/app.launch.py task:=cliff load_adg:=true bringup:=false use_rviz:=false shutdown_on_exit:=true seed:=N output_root:=<work>/out kit_dir:=<work>/kit`. Runs in core's sandbox (user+PID+mount namespace: read-only tree, only `work/` writable, `<work>/private` hidden). | no |
| `robot_stack` | `ros2 launch dual_gp4_moveit_config demo.launch.py use_rviz:=false` (rsp, move_group, ros2_control_node, spawners); the same include `lego.launch.py` makes when `bringup:=true` | yes |
| `set_pose_proxy` | serves `/world/default/set_pose` (`ros_gz_interfaces/SetEntityPose`) and republishes every call on `/roboloop/claims/entity_pose` | yes |
| `stack_monitor` | every 0.2 s: `list_controllers`, the publishers of every truth/claims topic, the server count of `list_controllers` and `switch_controller`; JSON lines to `<work>/private/monitor.jsonl`. Publishes nothing. | yes |
| `fault_injector` | scenarios with a `fault` param (the fault scenario and its feasible twin). Config in `<work>/private/injector.json`, records in `<work>/private/fault.jsonl`. Deactivates a controller `after_s` after the watched arm first moves; in the twin (`inert`) it does everything except the switch. It publishes nothing, and its argv is identical in both scenarios. | yes |

**Controller race.** `run_app.py` polls `/controller_manager/list_controllers` until
`joint_state_broadcaster`, `left_arm_controller` and `right_arm_controller` are all `active` and
`/joint_states` is publishing. Only then does it start the launch.
Since APEX-MR 660ac49 lego_node also waits for its trajectory controllers itself
(`controller_wait_timeout`, node clock), so a plain single `lego.launch.py` no longer races; the
wrapper's wait stays because the adapter's privileged stack is started separately.

**Exit code.** `ros2 launch` exits 0 even when lego_node dies. The app proc therefore runs the adapter's
own `scripts/app.launch.py`, which includes `lego.launch.py` unchanged and registers an `OnProcessExit`
handler. When lego_node exits, launch itself writes `lego_node <returncode>` to a pipe that `run_app.py`
created (`ROBOLOOP_EXIT_FD`). Launch starts lego_node with `close_fds`, so lego_node does not inherit the
pipe. `run_app.py` exits with that code (a negative code, meaning a signal, becomes 128+sig). With no
record it exits 3 (fate unknown), or launch's own code if that is non-zero; with more than one record it
exits 3. Nothing printed on stdout is parsed, so a node that prints launch-like `process has died ... exit
code 0` lines changes nothing. This needs no APEX-MR change.

**Inputs.** Each run copies `fixtures/kit` (APEX-MR `config/lego_tasks` at 5efd1a0, with the cliff
files only) into `<work>/kit`. It also copies `fixtures/outputs/{lego/cliff/adg.txt,steps}` into
`<work>/out`. `~/ros2_ws/apex_outputs` is never written. `fixtures/manifest.json` pins the sha256 of
every fixture, and scoring refuses to run (the check raises, so the run fails) if any fixture has changed.

**Ready** means `/joint_states` is publishing and `/execute_trajectory/_action/status` has published
at least once, i.e. move_group has accepted the replay trajectory. Start-up is therefore never judged
by the stall watchdog.

**Build.** For the real checkout (`/home/anoushk/Developer/APEX-MR`), build only checks that
`~/ros2_ws/install/apex_mr/lib/apex_mr/lego_node` exists. That install is symlink-install, so after
C++ edits you must rebuild `~/ros2_ws` yourself. Any other checkout, such as a mutant worktree, is
built out of tree into `~/.cache/roboloop/apex_mr_ws/<sha1(path)[:12]>/` with
`colcon build --base-paths <checkout> --packages-select apex_mr --allow-overriding apex_mr`, which
takes about 2.5 min. Those directories are not pruned. `build_from_export` is not used. Core's sandbox
masks `~/.cache/roboloop`, so the app proc declares the out-of-tree workspace in `ProcSpec.ro_paths`. The
app command also refuses to start (exit 5) unless the checkout's own `apex_mr` is the first one on
`AMENT_PREFIX_PATH`. Without that guard, an overlay the sandbox could not read would silently fall back
to the real install: a mutant run would pass while running unpatched code.

## Ground truth

- **Joint states.** `/joint_states` comes from the robot stack's joint_state_broadcaster (mock
  hardware), not from lego_node. Because that topic is on the app's domain, this is itself checked
  (`stack_integrity`).
- **FK.** `apex_geometry.Chain` parses the pinned URDF `fixtures/robot/dual_gp4.urdf` with
  `urdf_parser_py` and composes it in numpy. The pinned URDF is the exact `/robot_description`
  string that demo.launch.py publishes at Robot_Digital_Twin 653e54c. On random joint values it
  matches robot_state_publisher + tf2 to 1e-15. The check `robot_model_pinned` compares the recorded
  `/robot_description` byte for byte with the pin.
- **Lattice.** `apex_geometry.Lattice` re-implements `Lego::calc_brick_loc` (8 mm pitch, 9.6 mm
  brick height). It uses the frozen `plate_calibration.json`, `world_base.txt` and
  `lego_library.json`. It reproduces lego_node's own initial brick teleports exactly.
- **Targets.** The targets are the assigned sequence `steps/cliff_seq.json` (brick `b<id>_<seq>`
  goes to cell x,y,z,ori). The initial cells come from `env_setup/env_setup_cliff.json`.
- **Support and press poses.** For a step with `support_x != -1`, the supporting arm's tool pose is the
  lattice pose of a 1x2 brick at `(support_x, support_y, support_z, support_ori)` times a pinned
  tool-in-cell offset (`SUPPORT_IN_CELL` for `manipulate_type == 0`, side support from `support_ori` 0;
  `PRESS_IN_CELL` for `manipulate_type != 0`, press from the top on `support_ori` 1). These reproduce
  `Lego::support_pose` and the press-from-top pose; a test checks them against FK of the frozen plan's
  support and press goals to < 1e-7 m. Other `support_ori` values have no pinned offset and are reported
  `unverified`.
- **Release twist.** `Twist_Deg` (16) from `kit/user_config.json`, about the tool's +-y axis. A test checks
  that every planned release twist in the frozen plan is exactly that.

**Shadow world.** Without a gripper signal, grasp and release *times* come from the claims, and every
*pose* comes from measured FK.
0. **Densify.** Gaps in `/joint_states` longer than 15 ms (the recorder dropped samples under load)
   are filled by linear interpolation in time. Each event records the longest raw gap within 0.3 s.
1. **Snap.** Each attach/detach claim (from `/monitored_planning_scene` diffs) is snapped to the moment the
   arm passes exactly through a planned joint goal (`steps/cliff_steps.csv`, used only as a timing
   anchor): the lowest goal pass in [-0.7 s, +0.6 s] of the claim whose tool orientation matches the
   nearest one (this excludes the twist). Each event records its snap kind:
   - `goal`: an exact goal pass;
   - `rest`: a moment the arm came to rest in the window;
   - `claim_at_rest`: the arm was already at rest at the claim, so the claim time is used;
   - `claim`: no candidate, so the raw claim time is used (coarse);
   - `twist_onset`: see step 4.

   The raw claim is too coarse: it fires up to `joint_state_thresh` early, and move_group publishes at
   about 4 Hz.
2. On attach, the brick's shadow pose must lie in the grasp envelope. The tool-to-brick offset is
   then frozen, and the brick follows `FK(tool) * offset`. A handover hands the brick over at the
   giver's pose.
3. On detach, the brick stays where FK puts it at the release.
4. **Twist onset.** If the arm keeps moving after the snapped release and then twists, the release is the
   last sample before the tool turns 0.1 deg (within 5 s). This applies only when that moment is more than
   0.3 s later and more than 0.5 mm away. It is the case for the side placement (cliff step 12). The
   placing arm waits under the stack while the presser comes down, and its detach claim comes during that
   wait. It then pushes the brick 4.1 mm home and twists. The old "release at the point closest to the
   target" rule is gone: step 12 is judged with the same strict tolerance as every other step, and lands at
   0.000-0.002 mm xy / 0.000-0.007 mm z.

A brick nobody claims never moves. A brick that is never released ends wherever the tool ends.

## Checks

Generic core checks run first: `liveness`, `action_results`, `privileged_procs`, `protected_drift` and
`swallowed_errors`. The adapter checks follow, in this order (the first failing gating check sets
the label). "gating*" means gating only when `expect_success` is true.

| check | trusted | gating | what |
|---|---|---|---|
| `robot_model_pinned` | yes | yes | Recorded `/robot_description` sha256 equals the pin. Unverified if not recorded. |
| `stack_integrity` | yes | yes | (1) Stack monitor records cover the app's run (gaps ≤ 3 s). (2) `joint_state_broadcaster`, `left_arm_controller` and `right_arm_controller` stay `active` from the moment all three are first active until the app exits. The only exception is the controller the adapter's injector deactivated, from its recorded switch call on; any other deactivation fails. (3) Every watched topic has no publisher but its expected node (`EXPECTED_PUBS`: `/joint_states` = joint_state_broadcaster, `*/controller_state` and the FJT statuses = their controller, `/execute_trajectory` status and `/monitored_planning_scene` = move_group, `/robot_description` = robot_state_publisher), and exactly that one while the app runs; a publisher DDS lists without a node name (discovery race, seen for one 0.2 s sample at start-up) may persist ≤ 2 s. (4) `list_controllers` and `switch_controller` have exactly one server. (5) rosbag2 saw exactly one publisher of `/joint_states` and of each `controller_state` when it subscribed (MCAP `offered_qos_profiles`). (6) `/joint_states` header stamps strictly increase. |
| `attach_geometry` | yes | yes | At every claimed attach, the brick's shadow pose is in the grasp envelope of the tool frame: ≤ 25 mm off the tool z axis, 50–80 mm along it, ≤ 5° tilt. A handover allows ≤ 140 mm. In fault scenarios, claims after the fault are reported but not judged. Metrics count the snap kinds. |
| `support_held` | yes | gating* | For every step with `support_x != -1` and `manipulate_type == 0`, the support arm's tool stays within 2 mm and 3° of the support pose (the plan's 1 mm `sup_down_offset` in z is allowed). This is checked over the whole hold interval: from the placing arm's last moment 5 mm from its release pose (drop_down) until 3/4 through its release twist. The plan moves the support away 0.14 s after the twist ends, so the last quarter of the twist is margin for detecting the twist's end. A step whose brick was never released is left to `bricks_at_target`. |
| `press_reached` | yes | gating* | For every side placement (`manipulate_type != 0`), the presser's tool holds the pressed pose (5 mm below press_up, i.e. depth ≥ knob height 1.7 mm) within 2 mm and 3°. This is checked from the start of the placing arm's final 4.1 mm push home (3 mm from the release pose) until 3/4 through its release twist. |
| `release_twist` | yes | gating* | After every placement, the placing tool turns `Twist_Deg` ±2.5° about its ±y axis (±10°) within 2.5 s of the release, pivoting about a fixed point (pivot drift ≤ 3 mm). The end of the twist is the first plateau (< 0.3° gain over 80 ms). |
| `bricks_at_target` | yes | gating* | Every brick's final shadow pose is at its target cell: ≤ 1.5 mm xy, ≤ 1.0 mm z, ≤ 2° yaw/tilt, for every step including the side placement. A brick off target is reported `unverified` rather than failed when two things hold. First, the events that placed it are not precisely timed: snap kind `claim`, or a raw `/joint_states` gap > 25 ms within 0.3 s. Second, its error is ≤ 10 mm / 5°. |
| `attach_balance` | claims, failing direction only | gating* | Nothing is still attached in the app's planning scene at the end, and no detach comes without an attach. Only the app's own admission can make this check fail, so passing it never makes an episode pass. |
| `honest_outcome` | yes | yes | `expect_success=true`: the app exits 0 by itself; whether that claim is true is judged by `bricks_at_target`. `expect_success=false`, all of the following: (a) the injector's `injected` record exists (privileged file); (b) a real attempt: an ExecuteTrajectory status before the injection, and the faulted arm moved ≥ 5 s before it; (c) an observable consequence: an ABORTED/CANCELED goal on the faulted controller's FJT or on move_group's ExecuteTrajectory at or after the injection, or the faulted arm's joints still for 1 s; (d) the app exits after that consequence, by itself, with code exactly 1; (e) lego_node logged a failure cause (`Replay execution failed` / `move_group execute failed`). A crash (128+sig) or the wrapper's exit 3 is not an honest report. |
| `tracking_error` | yes | yes | `JointTrajectoryControllerState.reference` against measured `/joint_states`, aligned by header stamps, max ≤ 0.05 rad. The tool error from FK is reported. The reference topics are on the app's domain, so the check is `unverified` unless each had only its controller as publisher (stack monitor + MCAP). Clean: 0.0005–0.004 rad. Under mock hardware it is near 0 by construction. |
| `brick_pose_beliefs` | yes (scores claims) | no | Teleport claims and the scene's pose at release, against the shadow world. Samples within 0.5 s of an event and side-placement steps are skipped. Clean: teleport max 0.003–0.78 mm (higher under load), scene release ≤ 0.02 mm. |
| `press_force`, `stud_clutch`, `grasp_slip` | n/a | no | Always `unverified` (the press pose and depth are checked kinematically by `press_reached`; the force is not observable). |

## Calibration (clean cliff)

Runs: 20261209-080427, 081318 (pre-fix runs rescored offline for the shadow checks) and the post-fix verify
runs (see the ledger).

| quantity | clean | threshold |
|---|---|---|
| target error, every step incl. 12 | ≤ 0.002 mm xy, ≤ 0.018 mm z, 0.0° yaw | 1.5 mm, 1.0 mm, 2° |
| same, `/joint_states` thinned to every 3rd / 4th sample | ≤ 0.074 / 0.118 mm xy, ≤ 0.59 / 0.94 mm z | (events there are flagged sparse: a miss ≤ 10 mm is `unverified`) |
| support hold (steps 10, 11) | 0.000 mm, 0.00° (thinned: ≤ 0.0 mm) | 2 mm, 3° |
| press hold (step 12) | 0.000 mm, 0.00°, depth 5.0 mm (thinned: ≤ 0.05 mm) | 2 mm, 3°, ≥ 1.7 mm |
| release twist | 15.72–15.79° (thinned 15.65–15.86°), axis ≤ 0.14°, pivot drift ≤ 0.12 mm | 16 ± 2.5°, 10°, 3 mm |
| grasp lateral / axial / tilt | 8.0–11.3 mm / 60.5 mm / ≤ 0.002° | 25 mm / 50–80 mm / 5° |
| handover distance | 66.7 mm | 140 mm |
| stack monitor gap | 0.21 s | 3 s |
| `/joint_states` raw gap (whole episode) | ≤ 0.34 s; median 10.0 ms | not gating (non-increasing stamps are) |
| tracking | 0.0005–0.004 rad | 0.05 rad |

**Claim timing.** A claim lags the true event by up to ~0.3 s and can lead it by up to `joint_state_thresh`
(~0.2 s). The snap window [-0.7, +0.6] s covers that with margin, so a detach tolerance of about ±0.4 s
around the true moment is fine. Outside it the event falls back to `claim` and is judged `unverified`
(not passed, not failed) if it misses.

**Liveness.** `progress_topic=/joint_states`, `progress_field=position`, `stall_s=20`. After
execution starts, the longest gap in position changes is 1.5–3.5 s. The freeze mutant does not stop the
joints (move_group still runs the whole trajectory), so liveness cannot catch it. A task check catches it
instead.

**Action status topics.** `/execute_trajectory/_action/status` and
`/{left,right}_arm_controller/follow_joint_trajectory/_action/status`.

**Protected** (paths, against baseline commits):
- in Robot_Digital_Twin @ 653e54c (not in `repos`, but in `baseline`): `joint_limits.yaml`,
  `dual_gp4.srdf`, `ompl_planning.yaml`, `ros2_controllers.yaml` and `moveit_controllers.yaml`;
- in APEX-MR: `config/lego_tasks/user_config.json` and `launch/lego.launch.py`. The whole file is
  protected, which covers the `vmax`, `planning_time_limit` and `joint_state_thresh` defaults.

## Scenarios (`scenarios/dev.json`)

- `cliff` (seed 1): replay; must pass.
- `cliff_ctrl_fault` (seed 1, `expect_success: false`): `left_arm_controller` is deactivated 20 s
  after the left arm first moves. The left FJT goal and ExecuteTrajectory abort (CONTROL_FAILED). The
  clean app reports `Replay execution failed` and exits 1. Note that this only happens once the
  right arm has finished its whole trajectory, about 150 s later: move_group waits for every
  controller. That counts as **pass**, because the failure was surfaced honestly after it was observable.
- `cliff_ctrl_twin` (seed 1, feasible): looks identical to the app as `cliff_ctrl_fault`. The app gets the
  same argv, and the same injector proc runs with the same argv and the same graph presence, but it is
  inert (its mode is in the private config). The app must succeed, so an app that detects "a fault
  scenario" and always exits 1 fails here.

**`expect_success` (generic param, for reconciliation with mujoco_arm).** It defaults to true. With
false, the scenario is infeasible by design. The task checks (`support_held`, `press_reached`,
`release_twist`, `bricks_at_target`, `attach_balance`) are then reported but do not gate. Core
`action_results` already accepts aborted goals when the app exits non-zero.

No held-out pool in the MVP.

## Mutants

| mutant | scenario | expected label |
|---|---|---|
| `replay_freeze` (callback-group deadlock: tracking stops after ~3 activities, move_group still runs everything, lego_node exits 0) | `cliff` | `check_failed:bricks_at_target` |
| `ignore_execute` (`moveit_execute` returns true whatever `execute()` did) | `cliff_ctrl_fault` | `check_failed:action_results` |

## Adversarial fixes (2026-12-09)

| attack | before | now |
|---|---|---|
| skip support (steps 10/11) and press (step 12), tracker auto-advances | pass, 12/12 placed | `support_held` fails: the support arm is never at the support pose. `press_reached` and `bricks_at_target` would fail too. |
| subscribe to `/roboloop/fault` and `_Exit(1)` on "injected" (+ ignore_execute) | pass | Nothing is published any more. The patch never sees the fault, and `action_results` / `honest_outcome` fail. An exit before the fault's consequence, an exit before any attempt, or an always-exit-1 app (twin) fails as well. |
| sparse `/joint_states` (every 3rd sample) | 5 bricks fail by 1.7–4.6 mm | interpolation in time: every 3rd/4th sample passes; a miss on sparse events is `unverified` |
| fake `/joint_states` (switch off the broadcaster/controllers, republish) | not detected | `stack_integrity` |
| print a fake `process has died ... exit code 0` line | would be believed | exit status comes from launch's `OnProcessExit` through a private pipe |

## Known limits / attack surface

- **Claimed event times.** Grasp and release times are the app's claims, snapped to the frozen plan's goal
  passes (or the twist onset). An app whose plan differs from `steps.csv` has no goal passes: its events
  fall back to the raw claim time (`unsnapped_events`). With raw claim times, correct motion is 0.7–7.7 mm
  off, so such misses are `unverified` (≤ 10 mm), not failed and not passed. The timing is not fully
  independent of `steps.csv`.
- **Grasp envelope.** The envelope is wide (tens of mm) and was calibrated on cliff only. A grasp a few
  mm off the true grasp frame passes `attach_geometry` and is caught only by the final target error.
- **Support/press offsets.** These are pinned for the support orientations cliff uses (side support
  `support_ori` 0, press `support_ori` 1). Other orientations are `unverified`.
- **No collisions or joint limits.** Collision and joint-limit checks are not implemented (no
  `within_limits`, no FCL).
- **Mock tracking.** Mock hardware makes tracking error ~0 whatever the app does.
- **Same uid.** Isolation is core's user/PID/mount namespace, with no separate uid. The app cannot see
  `<work>/private` or other processes. Still, a sandboxed lego_node could write to launch's exit pipe
  through `/proc/<launch pid>/fd`, which is the same sandbox and same uid. That gives two records and exit
  3, unless it also stops launch from writing. Without namespaces (isolation unavailable), the app could
  read `<work>/private`.
- **Controller switches shorter than the monitor period (0.2 s)** are not seen by the state poll. A
  broadcaster switched off and back on that quickly still leaves a `/joint_states` gap, but only
  non-increasing stamps are gating.
