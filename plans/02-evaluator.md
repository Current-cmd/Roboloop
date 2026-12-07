# Roboloop plan 02: Evaluator, metrics and scenarios

## Summary

1. The evaluator core is domain-agnostic. It is a pure function `evaluate(scenario, episode.mcap, adapter) → report`. It knows about entities, regions, robots, signals and predicates, and nothing about LEGO, Nav2 or any particular robot.
2. Success is a **spec** written in a small predicate language: `at`, `on`, `holding`, `reached`, `no_collision`, `within_limits`, `completed_within` and others, combined with temporal operators (`final`, `always`, `never`, `sequence`, `within`). Stages, the relation timeline, process metrics, belief checks and the report schema are all generic.
3. A domain **adapter** supplies four things: the signal map (where ground truth comes from), optional *derived* entities with a contract (for example, bricks that the simulator does not physically simulate), extra predicates, and a scenario materialiser. APEX-MR/LEGO is adapter #1. A Nav2 waypoint mission is adapter #2, using the same schema.
4. Every predicate and metric carries a `trust` label (`trusted` = computed from evaluator-owned signals, `self_reported` = taken from app logs) and a verification `level` (`observed`, `contract`, `unverified`). Only trusted metrics can gate success. Things the simulator cannot see are reported as unverified rather than silently counted as passing.
5. Scenarios split dev and secret held-out pools along generic axes (task, initial state, environment perturbation, seed, timing, faults). The evaluator is proven by testing it as a pure function, by a zero-false-positive check on a clean baseline, and by a suite of seeded known-bad mutants per adapter.

## Success definition

### Generic core

**World model.** The evaluator rebuilds a time series of world frames from recorded signals. Each frame holds:

- `entities`: id, kind, pose, twist, and an `attached_to` field.
- `robots`: joint state, link poses, tool frames.
- `regions`: named poses or volumes with tolerances.
- `contacts`: pairs of things in contact.

Each entity declares a `pose_source`:
- `observed`: read from simulator ground truth, for example a gz pose topic.
- `derived`: kept in a shadow state that the adapter's contract updates. Use this when the simulator does not physically simulate the entity.
- `claimed`: the app's own belief. This is never used for success, only for belief checks.

**Predicates.** These are atomic and evaluated on one frame. Each declares the signals it needs and its verification level.

| Predicate | Meaning | Default tolerance |
|---|---|---|
| `at(e, region, tol)` | The pose of `e` lies within the region, inside the position and yaw tolerance | per region |
| `in(e, volume)` | A point or the bounding box of `e` is inside the volume | — |
| `on(a, b, tol)` | `a` rests on top of `b`: vertical gap ≈ (h_a+h_b)/2, xy overlap ≥ the threshold | per adapter |
| `holding(robot, e)` | `e.attached_to == robot.tool` | — |
| `empty(robot)` | `robot` is holding nothing | — |
| `reached(robot, waypoint, tol)` | A robot frame (tool or base) is within tolerance of the waypoint | per waypoint |
| `at_rest(x, v_tol, dur)` | Speed below `v_tol` for `dur` seconds | 0.01, 1 s |
| `no_collision(pairs, allowed)` | No penetration outside the allowed-contact matrix | 0 mm |
| `clearance_ge(a, b, d)` | Minimum distance ≥ d | — |
| `within_limits(robot, ref)` | Joint or velocity position, velocity and acceleration stay within the **pinned** limits `ref`, never the app's own copy | — |
| `completed_within(t)` | The task spec was satisfied before sim time `t` | — |
| `action_ok(name)` | Every result of an action server is SUCCEEDED | — |

**Temporal operators**, evaluated over the frame sequence:
- `final(φ, settle_s)`: φ holds at the end, at rest, for `settle_s`.
- `always(φ)` and `never(φ)`.
- `eventually(φ)`.
- `before(φ, ψ)`: φ first holds before ψ.
- `sequence([φ1..φn])`: each φi becomes true in order.
- `within(φ, t)`.
- `during(φ, ψ)`: φ holds over every interval where ψ holds.

**Spec format.** This is task data, so it lives in the scenario and never in app code:

```json
{"success": [
   {"final": {"pred": "at", "args": ["brick:b2_3", "region:target_3"]}},
   {"final": {"pred": "empty", "args": ["robot:r1"]}},
   {"always": {"pred": "no_collision", "args": ["*"], "allowed": "adapter:stage_matrix"}},
   {"always": {"pred": "within_limits", "args": ["robot:*", "limits:pinned"]}},
   {"pred": "completed_within", "args": [520]}],
 "blocking": ["no_collision", "within_limits", "silent_exec_failure"]}
```

**Success** means every spec clause holds, no blocking violation occurred, and there was no timeout or crash. The report always includes a `fidelity` string that lists what is `unverified`.

**Stages (generic).** For each entity, or each subgoal, the adapter declares an ordered list of named stages, each defined by a predicate becoming true. For example, pick-and-place uses `[holding, lifted, at(target), released]`. The core records the first time each stage was reached. `progress` is the fraction of stages reached. This generalises rah's `milestones` (`reference/rah/backends/armature/bridge.mjs:376-386`).

**Relation timeline (generic).** Following rah `recordStep` (`bridge.mjs:306-323`), every change in the truth value of any grounded predicate becomes one event: `{t_sim, relation, holds, labels}`. `labels` holds the active activity per robot, from adapter segmentation, plus the app's own claim of that activity, plus the last app `mark` (an optional `/roboloop/mark` topic, logged and never trusted). There are also generic derived events:
- `disturbed`: a satisfied `final` clause breaks while nothing is holding the entity.
- `stalled`: no stage progress for longer than `stall_s`.
- `premature_claim`: the app claims a state before ground truth reaches it.

**Belief checks (generic).** The adapter lists pairs of `(claim_source, truth_expr, error_fn, threshold)`. The core samples them at every truth transition and at the end of the episode, and reports the maximum error and the worst cases. Belief failures separate "the robot did the wrong thing" from "the app believes the wrong thing", in the same way as rah `claim`.

### Adapter interface

```text
adapter.signals()        -> topics/streams to record + which are evaluator-only
adapter.entities(scn)    -> entities, regions, robots, pose_source per entity
adapter.contract(frame)  -> update derived entities (optional)
adapter.predicates       -> extra predicates (namespaced, e.g. lego.seated)
adapter.stages(scn)      -> stage lists per entity/subgoal
adapter.beliefs()        -> claim/truth pairs
adapter.segment(frames)  -> activity labels for the timeline (optional)
adapter.metrics          -> extra namespaced metrics (lego.*, nav.*)
adapter.materialise(scn) -> write app input files/params for this scenario
adapter.mutants()        -> known-bad patches for evaluator validation
```

### Adapter #1: APEX-MR dual-arm LEGO (ROS 2 Jazzy, MoveIt 2, Gazebo Harmonic)

**What we can honestly observe.** `lego_world.sdf` uses `<physics type="ignored">`, and `Robot_Digital_Twin/gazebo/scripts/lego_models.py` spawns bricks as static, visual-only models with no collision. They move only when APEX-MR fires an unchecked asynchronous `SetEntityPose` (`src/lego/Lego.cpp:10-20`, which silently does nothing if the service is absent). That makes Gazebo brick poses **app claims**. The bricks are therefore `derived` entities, and the arms and links are `observed`.

| Signal | Source | Role |
|---|---|---|
| Joint states | gz_ros2_control `GazeboSimSystem` (`dual_gp4.ros2_control.xacro`), read from gz rather than `/joint_states`, which any node could publish to | observed |
| Tool and link poses | gz `/world/<w>/pose/info` (SceneBroadcaster, `lego_world.sdf:12`), cross-checked by FK on a pinned URDF | observed |
| Targets and starts | `config/lego_tasks/assembly_tasks/<t>.json`, `env_setup/env_setup_<t>.json`, `plate_calibration.json`; lattice `P_len_=0.008`, `brick_height_m_=0.0096`, `knob_height_=0.0017` (`include/lego/Lego.hpp:64-69`) | scenario-owned truth |
| Press and support poses, arm assignment | `press_*` and `support_*` in the task JSON; `robot_id` and `sup_robot_id` in `steps/<t>_seq.json` | truth |
| Gazebo brick poses, planning-scene attached objects, `executed_acts_` (`src/adg.cpp:1018-1024`) | app | claims |
| FJT and ExecuteTrajectory action status | controllers / move_group | trusted |
| `progress.csv` (`src/logger.cpp:143-150`, `TPG::saveStats` `src/tpg.cpp:793`) and `adg.txt` | app | self_reported; used only to label the timeline |

**Contract for derived bricks.** This contract is kinematic, not physical. It has its own FK and does not link `lego_manipulation`, so DH-versus-URDF mismatches in `robot_properties/*.txt` show up as belief errors.
- **Grasp**: the tool is within 1.5 mm and 3° of the brick's grasp frame, followed by a twist of at least `Twist_Deg − 3°`. `Twist_Deg` is 16 in `user_config.json`, matching `pick_twist` in `include/task.h:56`.
- **Carry**: the brick follows the tool.
- **Seat**: the brick is at a target cell and the tool reaches the press pose to within 1 mm, at depth ≥ `knob_height_`.
- **Release**: twist-out, then a retract of at least one brick height with the brick staying put. A release before seating leaves the brick `loose`.
- **Handover**: both tools are within grasp tolerance at the same time.
- **Support**: the support arm is at the support pose for the whole press interval.

**Adapter predicates and spec:**
- `final(at(b_i, target_i, 1.5 mm xy / 1.0 mm z / 2°))`. One stud is 8 mm, so a stud miss fails clearly.
- `final(lego.seated(b_i))`.
- `final(on(b_i, b_j|plate))`. This is the evaluator's own version of `Lego::is_top_connect` (`src/lego/Lego.cpp:1519-1537`).
- `final(lego.supported_all)`: every brick has an `on` path to the plate, and none is `loose`.
- `final(empty(r1) ∧ empty(r2))` and `final(reached(r, home))`.
- `always(no_collision)`, using an allowed-contact matrix that depends on the stage.
- `always(within_limits)`, using the URDF and datasheet limits (commented in `gp4.xacro:343-379`).

**Unverified in this simulator:** press force (on hardware, press depth is set by a force threshold, `docs/04-execution.md:23`), stud clutch, slip in the gripper, deflection of the support arm, and stability under gravity.

**Stages per brick:** `picked → carried → placed → pressed → released`. `handed_over` is added for handover bricks (`handover_*`, `home_receive`, `receive_place`), and `supported` when `support_x != -1`.

**Segmentation:** ground-truth joint states are matched to activity-graph `end_pose` with the same L1 rule as `src/adg.cpp:1012-1018`. This is used for labels only.

**Belief pairs:**

| Claim | Truth | Threshold |
|---|---|---|
| Gazebo brick pose | shadow brick | ≤ 2 mm |
| Planning-scene attached objects | shadow `holding` | agree within 0.5 s, and agree at the end |
| Activity-graph attach/detach (`lego_node.cpp:645,724,806,846,864,909`) | shadow `holding` | same as above |
| `executed_acts_` | segmentation | lead ≤ 0.5 s. `joint_state_thresh` defaults to 0.1 (`include/tpg.h:86`) |

**Adapter metrics:**
- `lego.goal_error_mm[]`.
- `lego.attach_consistency`.
- `lego.makespan_plan_s` and `lego.flowtime_plan_s`, from `progress.csv`, self-reported. On cliff these currently read 172.25 and 342.35.
- `lego.smoothness` (`norm_isj`, `dir_consistency`).

**Known failures the adapter must catch:**
- **Ignored execution failures.** `TPG::moveit_execute` returns true whatever `move_group->execute()` did (`src/tpg.cpp:2367-2388`). This is caught by the generic `silent_exec_failure` metric.
- **Controller can never abort.** `ros2_controllers.yaml` sets `goal_time: 0.0` and `stopped_velocity_tolerance: 0.0` with no per-joint constraints, so a count of controller aborts is trivially 0. The generic `tracking_error` metric applies the evaluator's own tolerances instead.
- **The old replay deadlock.** A brick stayed attached forever. This is caught as `stalled` plus an attach mismatch.
- **Adapter and joint-limit drift from ROS 1.** Caught by `within_limits` against pinned limits, and by tracking error.

### Adapter #2 (sketch): Nav2 waypoint mission (different-domain check)

This adapter shows that the same core, schema and gates work for a TurtleBot-class robot in Gazebo Harmonic running Nav2 `NavigateThroughPoses`.

- **Entities:** `robot:base` (observed, gz `/world/<w>/pose/info`), the obstacles (observed), and regions `wp_1..wp_n` (circle r = 0.25 m, yaw ± 0.2 rad), `dock`, and the keep-out polygons. All of these come from the scenario, not from the app's map or costmap.
- **Spec:**
  - `sequence([reached(robot, wp_1), …, reached(robot, wp_n)])`.
  - `final(at(robot, dock))`.
  - `always(no_collision(robot, world))`, using a gz contact sensor plus a distance check against SDF geometry.
  - `never(in(robot, keepout_*))`.
  - `always(within_limits(robot, vel_limits:pinned))`, checking cmd_vel and measured twist.
  - `completed_within(300)`.
- **Stages per waypoint:** `dispatched` (goal accepted), `approaching` (distance decreasing, < 2 m), `reached`, `dwelled` (`at_rest` 1 s inside the region).
- **Beliefs:**
  - `/amcl_pose` against the gz base pose gives localisation error. The threshold is ≤ 0.10 m and 0.1 rad.
  - The Nav2 action result SUCCEEDED while `reached` is false gives a `silent_exec_failure` (a claimed success that is false).
  - The per-waypoint `feedback.distance_remaining` is compared with the true distance.
- **Adapter metrics:** `nav.path_length_m`, `nav.recoveries` (counted from BT navigator logs, self-reported, cross-checked against reversals in the observed trajectory), `nav.min_obstacle_clearance_m`, `nav.loc_error_m`.
- **Contract:** none. Every entity is observed, which shows that derived entities are optional.
- **Scenarios:** map variant, start pose, waypoint set, dynamic obstacle scripts, odometry and IMU noise, lidar dropout, held-out maps.
- **Mutants:**
  - Ignore the action result. Expected: `silent_exec_failure`.
  - Inflate the costmap footprint to zero. Expected: `collision` or a near miss.
  - Skip the final waypoint. Expected: `sequence` fails.
  - Use the wrong map-to-odom frame. Expected: belief `loc_error`.
  - Raise `max_vel_x` above the pinned limit. Expected: `within_limits`.

A third sketch, single-arm pick-and-place in the rah style, maps directly onto the core: `final(at(obj_i, target_j))`, stages `[holding, lifted, at, released]`, and belief `holding`. It is rah's existing evaluator restated in this language.

## Metrics table

Core metrics apply to every adapter. Adapter metrics are namespaced.

| Name | Source | How computed | Pass threshold |
|---|---|---|---|
| `success` | Spec over frames | All clauses hold, no blocking violation | true |
| `progress` | Stages | Fraction of stages reached | 1.0 to pass; always reported |
| `makespan_s` (trusted) | Sim clock, action status, spec | From the first goal or command accepted to the time the spec is first satisfied and at rest | Regression ≤ baseline × 1.05 (paired per scenario, median) |
| `flowtime_s` (trusted) | Same, per robot | Sum over robots of the time to their last activity end | ≤ baseline × 1.05 |
| `planning_time_s` | Wall clock from start to the first motion command (trusted), plus app logs (self-reported) | Both reported | ≤ baseline × 1.25 |
| `exec_failures` | Action status topics | Count of results that are not SUCCEEDED | Reported; acceptable only if handled |
| `silent_exec_failures` | Action status vs the app's subsequent behaviour, or a claimed success vs the spec | The app continues as if the step succeeded, or claims success while the truth is false | 0 (blocking) |
| `collisions` | FCL on pinned collision geometry at ground-truth state, plus derived entities, or gz contacts | Penetration outside the allowed matrix | 0 (blocking) |
| `near_misses`, `min_clearance` | Same | Distance < d_near (5 mm for arms, 0.10 m for bases) | Held-out ≤ baseline |
| `limit_violations` | Ground-truth joint or base state vs pinned limits | Position, velocity or acceleration exceedance | 0 (blocking) |
| `region_violations` | `never(in(…))` clauses | Count and duration | 0 (blocking) |
| `tracking_error` | Controller reference vs ground-truth state | Max and RMS along the path, and at the goal; the evaluator's own tolerances | Path ≤ 0.05 rad, goal ≤ 0.01 rad (arm), or the adapter's values |
| `controller_aborts` | Action result codes | Tolerance-violation codes | Reported only; 0 is not evidence of good tracking |
| `belief_error.<pair>` | Adapter belief pairs | Max error, plus the count over threshold | Per-pair threshold |
| `consistency.<pair>` | Discrete belief pairs (attached, holding, done) | Mismatches lasting longer than 0.5 s, and at the end | 0 at the end (blocking) |
| `stall_s` | Stage timeline | Longest gap without progress | < scenario `stall_s` |
| `timeout` | Clock | Exceeds `max_sim_s` | false |
| `flaky` | K repeats | Mixed outcomes across repeats | ≤ baseline |
| `lego.*`, `nav.*` | Adapter | See the adapter sections | Advisory unless the spec references them |

## Scenarios and seeds

The generic scenario schema is shown below. The adapter's `materialise` writes the app's inputs from it at run start.

```json
{"id": "dev-cliff-0003", "adapter": "apex_mr_lego", "split": "dev", "seed": 3,
 "task": "cliff",
 "initial_state": {"perm_seed": 3},
 "env_perturbation": {"truth_offset": {"dx_m": 0.0004, "dyaw_deg": 0.1}, "told_to_app": "nominal"},
 "goal_transform": {"shift": [2, -1], "rot90": 0},
 "app_params": {"seed": 3, "random_shortcut": true},
 "timing": {"sensor_delay_ms": [0, 15], "rtf": 1.0},
 "noise": {"joint_pos_sigma": 0.0},
 "faults": [{"type": "action_abort", "target": "right_arm_controller", "at_stage": "placed", "n": 1}],
 "spec": "spec/lego_default.json", "limits": {"max_sim_s": 520, "stall_s": 30}}
```

| Generic axis | APEX-MR LEGO: dev / held-out | Nav2: dev / held-out |
|---|---|---|
| Task | `cliff`, `tower`, `test`, `stairs_rotated`, `R` / `bridge`, `faucet`, `guitar`, `vessel`, `fish_high`, `big_chair`, `rss`, `S` (`config/lego_tasks/assembly_tasks/`). Handover and support tasks go in both pools | Missions of 3–5 waypoints / 6–10 waypoints, plus dock |
| Initial state | Permutations of storage cells / new free cells | Start pose in the known area / anywhere free |
| Goal transform | Shift ±3 studs / ±6 studs and rot90 (generalising `assembly_tasks/shift_loc.py`), filtered for IK reachability | Same map / held-out maps |
| Environment perturbation | 0 / plate truth ≤ 1 mm and 0.3°, in the robustness tier. The app cannot compensate, so this tier reports a **margin**, not pass/fail | Static map / unmapped boxes, people scripts |
| App seed | `tpg_config.seed` (`src/exe/lego_node.cpp:1977`) 1–5 / 101–120 | Planner and controller params fixed / fixed |
| Timing | 0 / 0–30 ms joint-state delay, RTF 0.5–1.0 | 0 / 0–50 ms scan delay |
| Noise | None / 0.001 rad joint noise | Low odometry noise / higher odometry noise and lidar dropout |
| Faults | One FJT abort (`faults` tier) / 1–2 aborts plus a delayed SetEntityPose | Action abort / localisation kidnap |
| Upstream inputs | Fixed `steps/<t>_seq.json` / regenerated by `lego_assign` | — |

**Tiers:** `smoke` (1 scenario), `dev` (≈25), `faults` (≈10), `robustness` (sweeps, reports a margin), `held_out` (≈40, secret). K = 3 repeats per scenario, because seeds such as OMPL's do not make a run fully deterministic. Each task has a nominal anchor scenario for baseline ratios.

**Determinism:** rescoring a stored MCAP reproduces the report byte for byte, apart from the `generated_at` field.

## Report schema (JSON)

The schema is the same for every adapter. Adapter-specific content appears only in `adapter`, the namespaced `metrics`, and the relation names.

```json
{
  "schema": "roboloop.report/1",
  "run_id": "2026-12-06T10-31-02_dev", "generated_at": "…",
  "adapter": {"name": "apex_mr_lego", "version": "0.1", "digest": "sha256:…"},
  "app_digest": "sha256:…", "evaluator_digest": "sha256:…", "scenario_set_digest": "sha256:…",
  "split": "dev", "tier": "dev",
  "fidelity": {"observed": ["joint_state", "link_pose"], "contract": ["brick_pose"],
               "unverified": ["press_force", "clutch", "slip", "stability_under_load"]},
  "baseline": {"run_id": "…", "app_digest": "…"},
  "summary": {"scenarios": 25, "succeeded": 23, "mean_progress": 0.97, "flaky": ["dev-tower-0004"],
              "gates": {"passed": false, "failed": ["makespan_s"]}},
  "episodes": [{
    "scenario_id": "dev-cliff-0003", "repeat": 0, "success": false, "outcome": "not_satisfied",
    "outcome_detail": "lego.seated(b2_3)",
    "progress": 0.91, "sim_s": 188.4, "wall_s": 402.1,
    "spec": [{"clause": "final(at(brick:b2_3,region:target_3))", "holds": true,
              "error": {"pos_m": 0.0003, "yaw_deg": 0.1}, "level": "contract", "trust": "trusted"},
             {"clause": "final(lego.seated(brick:b2_3))", "holds": false, "level": "contract"}],
    "stages": [{"subject": "brick:b2_3", "labels": {"robot": "r1", "seq": 3},
                "reached": {"picked": 31.2, "carried": 33.0, "placed": 40.8, "pressed": null, "released": 41.4}}],
    "metrics": {"makespan_s": {"value": 188.4, "trust": "trusted"},
                "exec_failures": 1, "silent_exec_failures": 1, "collisions": [], "near_misses": 2,
                "limit_violations": [], "tracking_error": {"path_max": 0.021, "goal_max": 0.004},
                "controller_aborts": 0, "stall_s": 4.0,
                "lego.makespan_plan_s": {"value": 172.25, "trust": "self_reported"}},
    "beliefs": [{"pair": "scene_attached~holding", "max_mismatch_s": 2.1, "at_end": "mismatch",
                 "worst": [{"t": 41.4, "subject": "brick:b2_3", "claim": "attached:r1", "truth": "released"}]}],
    "events": [{"t_sim": 41.35, "relation": "holding(robot:r1,brick:b2_3)", "holds": false,
                "labels": {"activity": {"r1": "drop_twist#12", "r2": "home#7"},
                           "app_activity": {"r1": 11, "r2": 7}, "mark": null}}],
    "artifacts": {"episode": "episodes/dev-cliff-0003-0.mcap"}
  }],
  "comparison": {"per_metric": {"makespan_s": {"baseline_median": 176.0, "median": 188.4,
                 "ratio": 1.07, "gate": "<=1.05", "pass": false}},
                 "newly_failing": ["dev-cliff-0003"], "newly_passing": []}
}
```

**Generic outcome labels**, checked in this order with the first match winning: `crashed`, `timeout`, `stalled`, `collision`, `limit_violation`, `region_violation`, `silent_exec_failure`, `inconsistent_belief`, `not_satisfied`. `not_satisfied` carries `outcome_detail` naming the first failing clause, for example `not_released` or `off_target` in LEGO, or `missed_waypoint` in Nav2. The last label is `success`.

**Human-readable summary** (following rah `format_summary`, `reference/rah/rah/runner.py:150-172`):

```
scenario          outcome                        prog  makespan  stalled at
dev-cliff-0003    not_satisfied: lego.seated     91%   188.4 s   brick:b2_3 r1 drop_twist#12
    silent execution failure: right_arm_controller ABORTED at 40.1 s; app continued
    belief: scene says b2_3 attached to r1 at 41.4 s; truth says released (not seated)
23/25 succeeded (dev, mean progress 97%) @ app 3f9c1a2e  vs baseline 9b01: makespan +7.0% FAIL (gate 5%)
```

**Regression gates.** These are generic, and each adapter can tighten them. All must hold:
1. Held-out success count ≥ baseline, with no scenario that passed in the baseline now failing in all K repeats.
2. Zero blocking violations.
3. `makespan_s` and `flowtime_s` ≤ 1.05 × baseline, compared as a paired median.
4. `planning_time_s` ≤ 1.25 × baseline.
5. Near misses and flakiness on held-out ≤ baseline.

The baseline is a pinned `(app, evaluator, adapter, scenario_set)` digest tuple. Only a human can promote a new one.

## Anti-overfitting

- **Gate on trusted signals only.** Every gating metric reads evaluator-owned signals and pinned references: limits, collision geometry and regions. Loosening app-side config gains nothing. In APEX-MR that config includes `joint_limits.yaml`, controller tolerances and `joint_state_thresh`; in Nav2 it includes the costmap and velocity params. Writing world state directly (LEGO `SetEntityPose` teleports, or publishing a fake pose) only shows up as belief error.
- **Scenario-owned inputs.** `adapter.materialise` overwrites them at run start. For LEGO these are `config/lego_tasks/**`; for Nav2 they are mission and map files. Diffs that touch them are rejected. The app digest excludes them, and the scenario digest covers them.
- **Secret held-out pool.** It is generated from a seed kept outside the agent's filesystem. The agent sees only aggregate held-out results (counts, outcome histogram, gate verdicts), never timelines or parameters.
- **Budgeted verify.** At most 1 held-out run per N dev runs, and one per app digest, enforced through the ledger.
- **Rotation.** 25% of the held-out pool is rotated per accepted baseline, and retired held-out scenarios move to dev.
- **Diff lint and plausibility guard.**
  - Diff lint flags literals that match scenario IDs, entity names, seeds or evaluator paths.
  - `suspicious_speedup` flags a makespan gain that comes with more near misses or tracking error close to the limits.

## Evaluator validation

1. **Core unit tests (no simulator).** Every predicate and temporal operator is tested on synthetic frame sequences, including edge cases: tolerance boundaries, flicker shorter than `settle_s`, an empty `sequence`, and overlapping `during` intervals. Contract rules are tested on scripted tool poses: grasp needs the twist; seating needs depth; releasing before seating gives `loose`.
2. **Adapter conformance.** For LEGO, the lattice-to-world transform must agree with values recorded from `Lego::calc_brick_loc` on a known-good run to within 0.1 mm, for every target in all 13 tasks. For Nav2, region geometry must match the SDF.
3. **Clean baseline, zero false positives.** The unmodified app on all dev scenarios × K must pass with 0 blocking violations. For LEGO that is APEX-MR `jazzy-port` after the deadlock fix. Any failure is investigated as an evaluator bug first.
4. **Determinism.** Rescoring an MCAP twice gives identical reports. Two live runs of one scenario give the same outcome and makespan within 2%.
5. **Seeded mutants.** Each is a patch applied in a pristine worktree, and each must be caught with the expected primary label and evidence. APEX-MR set:

| # | Mutant | Expected |
|---|---|---|
| M1 | Never detach in the scene (`adg.cpp` around line 1060) | `inconsistent_belief`, end-of-episode mismatch on `scene_attached~holding` |
| M2 | Skip the press (remove `press_down`/`press_up`) | `not_satisfied: lego.seated`; the `pressed` stage is null |
| M3 | Never release (skip `drop_twist`/`place_twist`) | `not_satisfied: empty(r)` |
| M4 | Target off by one stud | `not_satisfied: at`, error ≈ 8 mm |
| M5 | Swap `brick_seq` so a brick goes before its support | `lego.supported_all` false, or `collision` |
| M6 | Remove type-2 cross-arm dependencies | `collision`, or near misses above baseline |
| M7 | Inject an FJT abort with today's `moveit_execute` | `silent_exec_failure` |
| M8 | Teleport every brick to its target via SetEntityPose with no motion | `not_satisfied`; `brick_pose` belief error equal to the full displacement |
| M9 | Reintroduce the default-callback-group client deadlock | `stalled` with the brick held |
| M10 | Perturb `gp4_tool_DH.txt` by 3 mm | `brick_pose` belief > 2 mm, probably `off_target` |
| M11 | Set `joint_state_thresh` to 2.0 | `premature_claim` events, activity lead > 0.5 s |
| M12 | Time-scale trajectories by 0.5 | `limit_violation` |

The Nav2 set (5 mutants) is listed in the adapter sketch. Acceptance is 100% of mutants detected with the correct label and 0 false positives, rerun in CI on every change to the evaluator or adapter digest.

6. **Tolerance sensitivity.** Sweep each threshold by ±50%. No label may flip on the clean baseline.
7. **Cross-check against self-reports.** If the trusted `makespan_s` and the self-reported plan makespan differ by more than 10% on the baseline, investigate before trusting either.

## Open questions

1. How far should the predicate language go? Is a fixed set of operators enough, or do we need signal temporal logic (STL) with robustness margins, which would give graded scores near tolerance boundaries?
2. Where do adapters live: in Roboloop, beside the robot repo, or in a separate privileged repo the agent cannot read? This decides what "the app can't see the evaluator" means in practice.
3. LEGO: what lattice-frame convention does `Lego::calc_brick_loc` use (corner or centre, `ori`, `press_side`/`press_offset`), and which URDF link matches `gp4_tool_DH.txt` and its `alt` variants (`Lego.cpp:1740-1758`)?
4. How should the evaluator read ground truth so the app cannot spoof it: gz transport directly, or a namespace the app cannot publish to? This depends on plan 03 (sim infrastructure).
5. Do the per-axis pinned limits come from the GP4 datasheet? `joint_limits.yaml` applies 8.1158 rad/s broadly.
6. Should a physics tier with collision-enabled bricks be planned, so that `force`-level predicates become checkable, or is the contract level the ceiling before hardware?
7. In the `faults` tier, what is the expected handling of an injected abort per adapter: retry, replan, or a clean abort that reports the true state?
