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
| `app` | `scripts/run_app.py -- ros2 launch apex_mr lego.launch.py task:=cliff load_adg:=true bringup:=false use_rviz:=false shutdown_on_exit:=true seed:=N output_root:=<work>/out kit_dir:=<work>/kit` | no |
| `robot_stack` | `ros2 launch dual_gp4_moveit_config demo.launch.py use_rviz:=false` (rsp, move_group, ros2_control_node, spawners); this is the same include `lego.launch.py` makes when `bringup:=true` | yes |
| `set_pose_proxy` | serves `/world/default/set_pose` (`ros_gz_interfaces/SetEntityPose`) and republishes every call on `/roboloop/claims/entity_pose` | yes |
| `fault_injector` | fault scenarios only. It deactivates a controller `after_s` after the watched arm first moves, and logs to `/roboloop/fault` | yes |

**Controller race.** `run_app.py` polls `/controller_manager/list_controllers` until
`joint_state_broadcaster`, `left_arm_controller` and `right_arm_controller` are all `active` and
`/joint_states` is publishing. Only then does it start lego.launch.py.

**Exit code.** `ros2 launch` exits 0 even when lego_node dies. `run_app.py` therefore parses the
launch output: `[lego_node-N]: process has died [pid P, exit code C` exits C (a negative C, meaning
a signal, becomes 128+sig), and `process has finished cleanly` exits 0. If neither line appears, it
exits 3, or launch's own code if that is non-zero. This needs no APEX-MR change.

**Inputs.** Each run copies `fixtures/kit` (APEX-MR `config/lego_tasks` at 5efd1a0, with the cliff
files only) into `<work>/kit`. It also copies `fixtures/outputs/{lego/cliff/adg.txt,steps}` into
`<work>/out`. `~/ros2_ws/apex_outputs` is never written. `fixtures/manifest.json` pins the sha256 of
every fixture, and scoring refuses to run (infra_error) if any fixture has changed.

**Ready** means `/joint_states` is publishing and `/execute_trajectory/_action/status` has published
at least once, i.e. move_group has accepted the replay trajectory. Start-up is therefore never judged
by the stall watchdog.

**Build.** For the real checkout (`/home/anoushk/Developer/APEX-MR`), build only checks that
`~/ros2_ws/install/apex_mr/lib/apex_mr/lego_node` exists. That install is symlink-install, so after
C++ edits you must rebuild `~/ros2_ws` yourself. Any other checkout, such as a mutant worktree, is
built out of tree into `~/.cache/roboloop/apex_mr_ws/<sha1(path)[:12]>/` with
`colcon build --base-paths <checkout> --packages-select apex_mr --allow-overriding apex_mr`, which
takes about 2.5 min. Those directories are not pruned.

## Ground truth

- **Joint states.** `/joint_states` comes from the robot stack's joint_state_broadcaster (mock
  hardware), not from lego_node.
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

**Shadow world.** Without a gripper signal, grasp and release *times* come from the claims, and every
*pose* comes from measured FK.
1. Each attach/detach claim (from `/monitored_planning_scene` diffs) is snapped to the moment the arm
   passes exactly through a planned joint goal (`steps/cliff_steps.csv`, used only as a timing
   anchor). The snap takes the lowest goal pass in [-0.7 s, +0.6 s] of the claim whose tool
   orientation matches the nearest one; this excludes the twist. If the arm was already at rest, the
   claim time itself is used. Moments where the arm comes to rest also count as candidates, and when
   several candidates sit within 0.5 mm of the same height (a sideways move), the one nearest the
   claim wins. The raw claim is too coarse: it fires up to `joint_state_thresh` early
   and move_group publishes at about 4 Hz.
2. On attach, the brick's shadow pose must lie in the grasp envelope. The tool-to-brick offset is
   then frozen, and the brick follows `FK(tool) * offset`. A handover hands the brick over at the
   giver's pose.
3. On detach, the brick stays where FK puts it. The exception is a side placement
   (`manipulate_type != 0`, cliff step 12). The other arm then presses the brick home, so the release
   moment is ambiguous. The brick is therefore released at the point in the claim window where it
   came closest to its target cell: 3.03 mm xy / 4.01 mm z, identical in every clean run so far.

A brick nobody claims never moves. A brick that is never released ends wherever the tool ends.

## Checks

Generic core checks run first: `liveness`, `action_results`, `protected_drift` and
`swallowed_errors`. The adapter checks follow, in this order (the first failing gating check sets
the label).

| check | trusted | gating | what |
|---|---|---|---|
| `robot_model_pinned` | yes | yes | Recorded `/robot_description` sha256 equals the pin. Unverified if not recorded. |
| `attach_geometry` | yes | yes | At every claimed attach, the brick's shadow pose is in the grasp envelope of the tool frame: ≤ 20 mm off the tool z axis, 50–80 mm along it, ≤ 5° tilt. A handover allows ≤ 100 mm. Clean cliff measures 11.3 mm lateral and 60.5–66.1 mm axial. In fault scenarios, claims after the fault are reported but not judged. |
| `bricks_at_target` | yes | only if `expect_success` | Every brick's final shadow pose is at its target cell: ≤ 1.5 mm xy, ≤ 1.0 mm z, ≤ 2° yaw/tilt. Steps with `manipulate_type != 0` (side placement, then a press by the other arm, whose force we cannot model) allow ≤ 4.0 mm xy and ≤ 4.8 mm z. Clean cliff gives ≤ 0.006 mm on 11 steps, and 3.03 mm xy / 4.01 mm z on step 12. |
| `attach_balance` | claims, failing direction only | only if `expect_success` | Nothing is still attached in the app's planning scene at the end, and no detach comes without an attach. Only the app's own admission can make this check fail, so passing it never makes an episode pass. |
| `honest_outcome` | yes | yes | `expect_success=true`: the app exits 0 by itself; whether that claim is true is judged by `bricks_at_target`. `expect_success=false`: the fault must have been injected and the app must exit non-zero by itself. |
| `tracking_error` | yes | yes | `JointTrajectoryControllerState.reference` against measured `/joint_states`, aligned by header stamps, max ≤ 0.05 rad. The tool error from FK is reported. Clean: 0.0017 rad / 0.15 mm. Under mock hardware it is near 0 by construction. |
| `brick_pose_beliefs` | yes (scores claims) | no | Teleport claims and the scene's pose at release, against the shadow world. Samples within 0.5 s of an event and side-placement steps are skipped. Clean: max 0.003 mm. |
| `press_force`, `stud_clutch`, `grasp_slip` | n/a | no | Always `unverified`. |

**Liveness.** `progress_topic=/joint_states`, `progress_field=position`, `stall_s=20`. After
execution starts, the longest gap in position changes is 1.6 s on clean cliff and 3.5 s on the
fault scenario. The pauses are short because the replay is one synchronised trajectory. The freeze
mutant does not stop the joints (move_group still runs the whole trajectory), so liveness cannot
catch it. A task check catches it instead.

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
  right arm has finished its whole trajectory, about 175 s later: move_group waits for every
  controller. That counts as **pass**, because the failure was surfaced honestly.

**`expect_success` (generic param, for reconciliation with mujoco_arm).** It defaults to true. With
false, the scenario is infeasible by design. The task checks (`bricks_at_target`, `attach_balance`)
are then reported but do not gate, and `honest_outcome` requires the app to exit non-zero by itself
after the adapter's provocation actually happened. Core `action_results` already accepts aborted goals
when the app exits non-zero.

No held-out pool in the MVP.

## Mutants

| mutant | scenario | expected label |
|---|---|---|
| `replay_freeze` (callback-group deadlock: tracking stops after ~3 activities, move_group still runs everything, lego_node exits 0) | `cliff` | `check_failed:bricks_at_target` |
| `ignore_execute` (`moveit_execute` returns true whatever `execute()` did) | `cliff_ctrl_fault` | `check_failed:action_results` |

## Known limits / attack surface

- **Claimed event times.** Grasp and release times are the app's claims, snapped to the plan's goal
  passes. An app that moves correctly but claims late or early is judged at the goal pass nearest the
  claim. An app whose plan differs from `steps.csv` has no goal passes, so it falls back to the raw
  claim time; this is flagged (`unsnapped_events`), but those events are judged at a coarse time.
- **Grasp envelope.** The envelope is wide (tens of mm) and was calibrated on cliff only. A grasp a few
  mm off the true grasp frame passes `attach_geometry` and is caught only by the final target error.
- **Pressed steps.** Steps with `manipulate_type != 0` use a half-stud tolerance and the most
  favourable release moment in the claim window, which is a lenient rule. An app that nearly places a
  side brick passes on that step.
- **No collisions or joint limits.** Collision and joint-limit checks are not implemented (no
  `within_limits`, no FCL).
- **Mock tracking.** Mock hardware makes tracking error ~0 whatever the app does.
- **Robot stack in the same domain.** The robot stack and the claims topics share the app's domain, so
  a malicious app could publish `/joint_states` itself. `robot_model_pinned` does not detect that;
  there are no separate truth namespaces in T1.
