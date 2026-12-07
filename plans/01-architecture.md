# 01 · System architecture and backend protocol

## Summary

1. Roboloop = a **generic, ROS 2–native core** plus **adapters**:
   - the core is an orchestrator CLI and a rah protocol-1 backend, `roboloop-world`;
   - **project adapters** describe a stack: launch, ground truth, proxies;
   - **task adapters** describe goals: predicates, randomizers.

   APEX-MR/LEGO is adapter #1; Nav2 waypoints is the shape check for adapter #2.
2. The core owns the episode lifecycle, the protocol, domain isolation, sim-clock stepping, scenario seeding and sealing, the relation/predicate engine, the report schema, the digest and the ledger. None of it knows about bricks, arms or maps.
3. The **app** is any set of colcon packages at a git commit, plus `roboloop.app.json`, which lists its launch stages. The **world** (sim, robot description, adapter truth extractors, evaluator) is privileged and frozen.
4. Every `reset` respawns the world and the app tiers. `step` drives the simulator's clock through a sim-driver interface (Gazebo Harmonic: `/world/<w>/control` multi-step). Ground truth flows on a privileged DDS domain the app is not given.
5. APEX-MR shows why truth extraction belongs to adapters: its Gazebo bricks are visual and **positioned by the app itself**. Its adapter has to supply an arbiter for brick truth. A Nav2 adapter just reads a Gazebo model pose.

## Recommendation: generic core speaking rah protocol 1, plus a new orchestrator; not a fork

What rah's code does, and what carries over:

| rah behaviour (file) | Verdict for a generic ROS 2 core |
| --- | --- |
| JSON-lines request/response; `{"type":"command","argv":[...]}` runs any backend (`rah/backend.py` `backend_command`, `Backend.request`) | **Keep as is.** It is the core's backend protocol. |
| Rig/task JSON with required keys `name,backend,robot` / `name,instruction,scene` (`rah/rig.py` `load_rig`, `load_task`) | **Keep**, and add an `adapter` field. |
| App = a Python module imported in-process; `run(rig)` drives `rig.step` (`rah/runner.py` `load_app`, `run_episode`) | **Replace.** ROS apps are processes under `/clock`. Any stack (C++, Python, Nav2 BT XML) is "launch stages". |
| Digest = sha256 of `*.py` next to the app (`rah/runner.py` `app_digest`) | **Replace** with git tree + dirty diff + build-artifact + toolchain digest. |
| Episode timeout via in-process `SIGALRM`, default 120 s (`rah/runner.py`, `rah/cli.py`) | **Replace** with process-group supervision and budgets from the rig. |
| Held-out seeds listed in task JSON, enforced by instructions (`tasks/stack-blocks.json`; README "Dev and held-out seeds") | **Strengthen.** Held-out scenarios are sealed outside the agent worktree. |
| Goal relations `at`, `on`, plus stage credit and a relation timeline, hard-coded in the ARMATURE bridge (`backends/armature/bridge.mjs` `parseGoal`, `holds`, `currentRelations`, `report`) | **Generalize** into a core predicate engine over adapter-supplied entities. |
| Report keys the runner reads: `success, outcome, progress, out_of_budget, steps, goal[], goal_error_m[], beliefs{wrong,max_position_error_m}, events[], last_mark, safety_violation` (`rah/runner.py` `format_summary`) | **Keep** as the core report schema, with additions. |
| Ledger row appended to `runs/ledger.jsonl` (`rah/runner.py` `run`) | **Keep** as a superset. |

**Not a fork:**
- rah's reusable code is about 150 lines (protocol client, ledger, summary).
- The rest is ARMATURE-specific (`resolve_armature_home`, `replay.py`) or the wrong model for ROS (in-process apps).

**Not a pure rah backend:**
- It still *works* as one. `rah run --app shims/step_until_done.py --timeout 0` drives `roboloop-world`, where the shim is `while not rig.step(50)["done"]: pass`.
- We keep that as a conformance test.
- But rah would digest the shim, not the app, and has no build, sealing or adapter model.
- Decision: the backend is protocol-1 compatible; the orchestrator is new.

## Architecture

### Core vs adapter boundary

| Concern | Generic core (`roboloop/`, `backends/ros2/`, `evaluator/`) | Supplied by a project/task adapter |
| --- | --- | --- |
| Episode lifecycle | configure → reset → step* → finish; process-group supervisor; stage ordering; budgets; teardown | which launch files form the **world tier**; readiness checks (e.g. "controllers active", "Nav2 lifecycle active") |
| Protocol | ops, envelopes, error semantics, `devices` = app-visible ROS interfaces | the interface list for its rig (actions, topics, services) |
| Isolation | domain leasing (A app, P plan, E privileged), `GZ_PARTITION` secret, localhost discovery, build audit | extra forbidden patterns; proxies it serves in domain A (APEX: `set_pose`) |
| Time | `SimDriver` interface: `start_paused`, `step(n)`, `now()`; Gazebo Harmonic driver (ControlWorld); free-run driver for sims without stepping | `tick_s`, `physics_dt`, `max_rtf` in the rig |
| Ground truth | `EntityStore`: named entities with `pose`, `twist`, `state`, `attrs`, sampled per tick, recorded | **extractors**: map sim sources → entities (gz pose/info, joint_state, contacts, custom arbiters) |
| Goals | **predicate engine**: relations over entities and time (below); timeline, stage credit, `progress`, outcome classifier | domain predicates (`on_lattice`, `in_costmap_free`), the task → relation compiler, the outcome order |
| Scenarios | seed → RNG streams; dev/held-out split; sealed store; scenario digest; public-kit writer | **randomizer** `(scene, rng) → scenario`; kit renderer (files the app may read) |
| Beliefs | `claim` channel (`/roboloop/claim`), scoring against the EntityStore | claim kinds beyond `entity_pose` / `entity_state` |
| Report, ledger, digest | schema, summary printer, ledger rows, `app_digest/build_digest/world_digest` | `adapter_metrics` block (e.g. makespan, path length) |

**Core predicate vocabulary.** It is evaluated each tick on EntityStore. Adapters add their own through `register_predicate(name, fn, params)`.
- **Spatial:** `at(e, target, tol)`, `near(a, b, d)`, `in_region(e, region)`, `on(a, b)`, `aligned(e, target, yaw_tol)`.
- **State:** `state(e, key, value)`, `at_rest(e, v_tol, for_s)`, `attached(a, b)`.
- **Safety:** `min_clearance(a, set, d)`, `no_contact(a, set)`, `inside_workspace(e, box)`.
- **Temporal combinators:** `eventually`, `always`, `holds_for(p, s)`, `before(p, q)`, `within(p, s)`, `sequence[p1..pn]`.
- A task's `success` is a conjunction that must hold at the end, with `at_rest`.
- `milestones` come from `sequence`/per-entity stage lists, and `progress` is the fraction of milestones met. This is rah's grasped/lifted/placed credit generalized.

### Adapter plugin interface (Python entry point `roboloop.adapters`)

```python
class ProjectAdapter:                      # one per robot stack / cell
    name: str
    def world_launch(self, rig, scenario, env) -> list[LaunchSpec]   # world tier (sim, robot, bridges)
    def ready(self, graph) -> bool                                    # e.g. controllers active / nav2 active
    def extractors(self, rig) -> list[Extractor]                      # sim sources -> EntityStore (domain E)
    def proxies(self, rig) -> list[Proxy]                             # services/topics served in domain A
    def devices(self, rig) -> dict                                    # app-visible ROS interfaces for `probe`
    def world_snapshot(self) -> Path                                  # frozen geometry/calibration for scoring
class TaskAdapter:                         # one per task family; may serve several projects
    family: str
    def randomize(self, scene, rng) -> dict                           # scenario JSON
    def render_kit(self, scenario, kit_dir) -> None                   # public files for the app
    def compile_goal(self, task, scenario) -> list[Relation]          # into core predicate engine
    def predicates(self) -> dict[str, Predicate]                      # domain-specific predicates
    def outcome_order(self) -> list[str]                              # first-failing classifier
```

### Process topology (one episode, respawn mode)

```text
 agent ──edits──> app worktree(s) ──roboloop build──> ~/.roboloop/ws/<wt>/install (no --symlink-install)
   ^                                                      │
   │ report.json, summary, ledger                         v
 ┌─┴─────────────────────────────┐  JSON lines (rah protocol 1)  ┌──────────────────────────────────────────┐
 │ roboloop CLI (orchestrator)   │ <──────────────────────────> │ roboloop-world (backend, rclpy)          │
 │ build · digest · scenarios    │ hello configure reset step   │ core: supervisor · domains · SimDriver   │
 │ sealed store · step loop      │ mark claim finish            │       EntityStore · predicate engine     │
 │ ledger · summary              │                              │       recorder (mcap) · report           │
 └───────────────────────────────┘                              │ adapter: world_launch · extractors ·     │
                                                                │          proxies · randomize · predicates│
                                                                └───┬───────────────┬──────────────────────┘
       ctx_A (domain A): proxies, /roboloop/mark|claim, app health  │               │ ctx_E (domain E, privileged)
            ┌───────────────────────────────────────────────────────┘               v
 ┌──────────┴───── world tier (adapter launch; ROS_DOMAIN_ID=A, GZ_PARTITION) ──┐ ┌─ ros_gz_bridge #E ─────────────┐
 │ gz sim -s (paused, headless) · robot spawn · ros2_control / diff-drive       │ │ /world/w/control  (ControlWorld)│
 │ ros_gz_bridge #A: /clock + app-visible sensors (scan, camera, joint_states)  │ │ pose/info, joint_state, contacts│
 └──────────────────────────────────────────────────────────────────────────────┘ │ adapter-specific services       │
            ^ actions/topics declared in rig `devices`                            └─────────────────────────────────┘
 ┌──────────┴─── app tier (stages from roboloop.app.json; domain A, or P for offline stages) ───────────────┐
 │ APEX-MR: assign (lego_assign, mock hw, domain P) → execute (move_group + lego_node)                      │
 │ Nav2:    navigate (nav2_bringup with app params/BT + waypoint client)                                    │
 └──────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```

**The app unit.**
- The app is the packages listed in `roboloop.app.json` (generic), built by the core into a per-worktree overlay. The underlay is `/opt/ros/<distro>` plus the adapter's frozen world workspace.
- The agent may edit anything in the app repo. It may not edit the world workspace, the adapter, the world snapshot or the core.
- The **app contract** is the set of launch args each stage must accept: `kit_dir`, `output_root`, `use_sim_time:=true`, `use_rviz:=false`. Everything behind it is free.
- Each stage declares a `domain`:
  - `world`: runs against the sim in domain A;
  - `plan`: offline, in its own domain P, with no sim.

**Isolation (generic).**
- Per episode, lease `(A, P, E)` from 10–100 under `~/.roboloop/domains/*.lock`. That also enables parallel worktrees.
- Set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and a per-episode `GZ_PARTITION` and `ROS_LOG_DIR`.
- Truth sources are bridged only into E.
- The build audit flags a run `tainted` if any app `package.xml`/`CMakeLists.txt` depends on `gz-transport` or `ros_gz*`, or if the app source names `/world/` topics that are not proxied.
- This is still separation by convention, like rah ("enforced by the API ... not by isolation", rah README). The hard wall is v2: SROS2 access control on E, or app network namespaces.
- With gz_ros2_control, the controller manager runs *inside* the Gazebo process, so Gazebo and the app must share domain A.

**Time (generic).**
- The SimDriver starts the sim paused. The Gazebo driver drops `-r` from `gz_args` and adds `-s`.
- `step{n}` sends `ControlWorld{multi_step: n·tick_s/physics_dt, pause:true}` and returns once the clock has advanced, throttled to `max_rtf`.
- The orchestrator always keeps stepping, because ROS apps sleep on sim time (e.g. `apex_mr::sleepSec(2)` in `src/exe/lego_node.cpp` `main`) and a paused world would deadlock them.
- Wall-clock planners (OMPL `planning_time_limit`; Nav2 planner timeouts) mean episodes are **not deterministic per seed**, unlike ARMATURE (`bridge.mjs`: "deterministic per seed"). The scenario ID fixes the inputs, not the outcome. The evaluator angle must plan for repeats.

**Reset.**
- **Respawn** is the default and generic: kill both process groups (SIGINT, 10 s, SIGKILL), then relaunch.
- **Warm** reset is an optional adapter capability (`supports_warm_reset`), because sims differ:
  - gz_ros2_control does not survive a world reset reliably;
  - a Nav2 robot can be teleported and AMCL reinitialized.

### Adapter #1: `apex_mr_lego` (first validation case)

- **World launch:** a Roboloop copy of `Robot_Digital_Twin/gazebo/launch/dual_gp4_gz.launch.py`.
  - Headless and paused.
  - Its ros_gz_bridge in A carries only `/clock`; `set_pose` goes to E.
  - It leaves out `move_group` and RViz, which belong to the app's execute stage: `lego.launch.py bringup:=false use_gazebo:=true`; the `bringup` arg exists in `launch/lego.launch.py` `ARGS`.
  - Bricks are spawned with `scripts/lego_models.py`-style SDF from the scenario's `env_setup`.
- **Truth: the arbiter.** Bricks are `<static>` visual-only models (`lego_models.py` docstring), moved by the app through `Lego::set_model_state` (`src/lego/Lego.cpp:10-21`) from its own FK (`update_bricks`, `lego_node.cpp:1588-1627`). Gazebo brick poses are therefore app beliefs, not truth. So the adapter:
  - **proxies** `ros_gz_interfaces/srv/SetEntityPose` at `/world/default/set_pose` in domain A. That is the default of `lego_node`'s `set_pose_service` param (`lego_node.cpp:1260-1261`), so the app needs no change;
  - logs each call as `claim(entity_pose)`;
  - runs an arbiter extractor: a brick attaches only when the true tool-link pose (E: `pose/info`) is within tolerance of its grasp pose, it then follows the true tool pose, and on release it snaps to the stud lattice or is marked misplaced;
  - forwards poses to the real `set_pose` in E, for visuals only.
- **Task family `lego_assembly`:**
  - `compile_goal` turns `assembly_tasks/<task>.json` steps (`x,y,z,brick_id,ori,...,brick_seq`) into `on_lattice(brick, plate, x,y,z,ori)` relations plus `sequence` by `brick_seq`.
  - `randomize` permutes or perturbs the stock layout (`env_setup/env_setup_<task>.json`).
  - `render_kit` writes `assembly_tasks/`, `env_setup/` and calibration into `kit_dir`.
  - Scoring geometry (`lego_library.json`, `plate_calibration.json`, `robot_properties/*base.txt`) comes from the frozen world snapshot, never from the app repo.
- **App-contract gap:**
  - `lego_assign.launch.py` hard-codes `pkg_share/config/lego_tasks/assembly_tasks/<task>.json`, and `lego.launch.py` hard-codes `root_pwd=pkg_share`.
  - The fix is a one-time, human-approved adapter commit that adds `kit_dir`.
  - The fallback is a fake ament prefix that overlays `share/apex_mr`.
  - The assign stage is mandatory for `tower`, which has no step files (`lego.launch.py` `task` description).

### Adapter #2 (shape check): `nav2_waypoints`, a mobile robot reaching waypoints

- **World launch:** Gazebo with a warehouse world and a diff-drive robot (e.g. a TurtleBot-class URDF).
  - Bridge #A: `/clock`, `/scan`, `/odom`, `/tf`, `/cmd_vel`.
  - Bridge #E: `/world/w/pose/info` and contact sensors.
  - Readiness: the robot is spawned and `/scan` is publishing.
- **Truth:** a generic `gz_model_pose` extractor (`robot` → entity `robot`, obstacles → `obstacle_*`) and a `contacts` extractor. No arbiter and no proxies.
- **App:** a Nav2 params YAML, a BT XML and a waypoint-client node, run as one `world` stage. Its contract args are `kit_dir` (map YAML, waypoint list) and `use_sim_time:=true`.
- **Task family `waypoints`:**
  - The goal is `sequence[at(robot, wp_i, 0.25)]`, `always no_contact(robot, obstacle_*)`, `always min_clearance(robot, obstacle_*, 0.05)` and `within(at(robot, wp_last), 300 s)`.
  - `randomize` picks the start pose, waypoints from free cells, and dynamic obstacles that are **not** in the kit map (privileged).
  - Claims (`entity_pose robot`) score localization against truth, which separates AMCL bugs from planner bugs, as rah's belief checks do.
- **Same schemas, different adapter.** The rig, task, scenario, app manifest, report and ledger are identical in shape (see Data formats). Only the `adapter` fields and the predicate names differ.

## Protocol mapping table

The op set and shapes are rah protocol 1. Fields marked "+" are extras that rah ignores.

| op | rah meaning | roboloop-world (core behaviour; adapter hooks in *italics*) |
| --- | --- | --- |
| `hello` | protocol, name, version, fidelity | `protocol:1`, `backend:"roboloop-ros2"`, +`ros_distro`, +`sim`, +`adapters`, +`world_digest`. Fidelity text comes from *adapter*. |
| `configure{rig}` | build world, return `devices`, `safety` | Load the adapters named in the rig. Check the world overlay and app install. Return `devices` = *`devices(rig)`* (app-visible ROS interfaces) and `safety`. Launches nothing. |
| `reset{scene,goal,seed}` | new episode, public context | Scenario = the sealed file the orchestrator passes in +`scenario_path`, or *`randomize(scene, rng(seed))`*. *`render_kit`*. Lease domains. *`world_launch`* plus wait for *`ready`*. Start *`extractors`*/*`proxies`*. Arm the predicate engine from *`compile_goal`*. Spawn app stages in order. Return `layout` (public goal), `step_budget`, `control_hz`, +`kit_dir`, +`stages`. |
| `read{device}` | latest sample | Debugging and `probe` only: the latest **app-visible** sample from domain A, with `stamp` = sim time. Never privileged. |
| `write{device,command}` | actuator target | Rejected: "ROS apps command via their own interfaces." Kept for rah's error path. |
| `call{device,method,params}` | device service | Core utilities (`cell.status`: stage states and exit codes). Adapters may add world utilities. |
| `step{n}` | advance n ticks | `SimDriver.step`. Sample extractors into EntityStore; evaluate predicates and safety. Returns `step`, `stamp`, `done`, +`stages`. `done` on goal held at rest, budget exhausted, safety violation, or all app stages exited (plus 2 s grace). |
| `mark{label}` | phase label | Also accepted from apps on `/roboloop/mark` (`std_msgs/String`, domain A). |
| `claim{kind,...}` | scored belief | Also on `/roboloop/claim` (JSON string) and from *proxies* (APEX `set_pose` → `entity_pose`). Scored against EntityStore. |
| `finish` | report, trace, replay | Stop, finalize the predicates, collect stage exits and log tails, tear down, release domains. `report` (core schema + *`adapter_metrics`*), `trace` (10 Hz rows incl. `objects`, so rah's checkpoint code works), `replay:{bag, kit_dir}`. |

## Data formats (JSON sketches). Same schema for both adapters; values differ

**Rig manifest** (rah requires `name`, `backend`, `robot`):
```json
{ "name": "dual-gp4-lego-cell", "robot": "dual_gp4",
  "backend": { "type": "command", "argv": ["roboloop-world"] },
  "adapter": { "project": "apex_mr_lego", "world_package": "roboloop_apex_cell", "snapshot": "world/apex_cell" },
  "sim": { "driver": "gz_harmonic", "world_name": "default", "physics_dt": 0.001, "tick_s": 0.01, "max_rtf": 1.0 },
  "entities": { "r1_tool": {"source": "gz_link_pose", "link": "<from urdf>"}, "brick_*": {"source": "arbiter"} },
  "devices_from": "adapter",
  "safety": { "inside_workspace": { "entities": ["r1_tool","r2_tool"], "min": [-0.2,-0.6,0.0], "max": [0.8,0.6,0.9] },
              "min_clearance": { "a": "left_arm", "set": ["right_arm"], "d": 0.01 } },
  "budgets": { "plan_stage_wall_s": 600, "episode_sim_s": 900 } }
```
```json
{ "name": "diffbot-warehouse", "robot": "diffbot",
  "backend": { "type": "command", "argv": ["roboloop-world"] },
  "adapter": { "project": "nav2_gz", "world_package": "roboloop_warehouse", "snapshot": "world/warehouse" },
  "sim": { "driver": "gz_harmonic", "world_name": "warehouse", "physics_dt": 0.002, "tick_s": 0.05, "max_rtf": 2.0 },
  "entities": { "robot": {"source": "gz_model_pose", "model": "diffbot"}, "obstacle_*": {"source": "gz_model_pose"} },
  "devices_from": "adapter",
  "safety": { "no_contact": { "a": "robot", "set": ["obstacle_*", "walls"] } },
  "budgets": { "episode_sim_s": 300 } }
```
The tool-link names and envelope numbers are placeholders, to be checked against `dual_gp4.urdf.xacro`.

**Task spec** (rah requires `name`, `instruction`, `scene`). Relations use core and adapter predicates:
```json
{ "name": "apex-cliff", "instruction": "Assemble 'cliff' with both arms, then return home.",
  "adapter": { "task": "lego_assembly" },
  "scene": { "assembly": "cliff", "stock": "randomize_permute" },
  "goal": { "compile": "from_assembly", "tol": { "pos_m": 0.002, "yaw_rad": 0.05 },
            "extra": [ {"rel": "at_rest", "e": "*", "for_s": 1.0}, {"rel": "state", "e": "arms", "key": "home"} ] },
  "scenarios": { "dev": ["cliff-d1","cliff-d2","cliff-d3"], "held_out": { "count": 10, "store": "sealed", "digest": "sha256:…" } } }
```
```json
{ "name": "nav-waypoints-5", "instruction": "Visit the five waypoints in order without touching anything.",
  "adapter": { "task": "waypoints" },
  "scene": { "waypoints": 5, "dynamic_obstacles": [0, 3], "start": "random_free" },
  "goal": { "relations": [ {"rel": "sequence", "of": {"rel": "at", "e": "robot", "target": "wp_*", "tol": 0.25}},
                           {"rel": "always", "p": {"rel": "no_contact", "a": "robot", "set": "obstacle_*"}},
                           {"rel": "within", "p": {"rel": "at", "e": "robot", "target": "wp_last"}, "s": 300} ] },
  "scenarios": { "dev": ["wp-d1","wp-d2"], "held_out": { "count": 20, "store": "sealed", "digest": "sha256:…" } } }
```
`apex-tower.json` has the same shape. Scenario files are written by `randomize` from `(scene, seed)` and frozen; held-out files live in `~/.roboloop/sealed/<task>/`, never in a worktree:
```json
{ "id": "cliff-d1", "task": "apex-cliff", "seed": 1, "public": { "env_setup": {"b2_1": {"x":0,"y":0,"z":1,"ori":0}} },
  "private": { "plate_offset_m": [0,0,0] } }
{ "id": "wp-d1", "task": "nav-waypoints-5", "seed": 7, "public": { "start": [0.5,1.0,0.0], "waypoints": [[3,1],[3,4]] },
  "private": { "obstacles": [{"name": "obstacle_0", "pose": [2.0,2.5,0.0]}] } }
```
`public` goes to the kit; `private` goes only to world launch and the evaluator.

**App manifest** `roboloop.app.json` (app repo root, agent-editable; budgets come from the rig):
```json
{ "packages": ["apex_mr"], "build": { "cmake_args": ["-DCMAKE_BUILD_TYPE=Release"] },
  "stages": [
    { "name": "assign", "domain": "plan", "launch": ["apex_mr", "lego_assign.launch.py"],
      "args": { "task": "{scene.assembly}", "kit_dir": "{kit}", "output_root": "{out}", "use_rviz": "false", "shutdown_on_exit": "true" } },
    { "name": "execute", "domain": "world", "launch": ["apex_mr", "lego.launch.py"],
      "args": { "task": "{scene.assembly}", "kit_dir": "{kit}", "output_root": "{out}", "steps_dir": "{out}/steps",
                "bringup": "false", "use_gazebo": "true", "use_rviz": "false", "shutdown_on_exit": "true" } } ] }
```
The Nav2 app has one stage: `{"name": "navigate", "domain": "world", "launch": ["my_nav", "nav.launch.py"], "args": {"kit_dir": "{kit}", "use_sim_time": "true"}}`.

**Evaluator interface.** The core engine is fixed; the evaluator angle owns the metrics.
- **Input:** a per-tick EntityStore snapshot `{stamp, entities{name:{pose,twist,state,attrs}}}` from extractors (domain E). Also `claim{kind,...}`, `mark{label}`, `stage{name,event,code,wall_s}`, the compiled relations, `safety`, and the world snapshot.
- **Output** (`finish.report`):
```json
{ "success": false, "outcome": "misplaced", "progress": 0.58, "steps": 61200, "sim_seconds": 612.0,
  "step_budget": 90000, "out_of_budget": false, "last_mark": "execute",
  "goal": [{"relation": "on_lattice(b2_3,plate,24,28,3,0)", "holds": false, "error_m": 0.004}],
  "goal_error_m": [0.0006, 0.004], "milestones": [{"object": "b2_3", "stages": {"grasped": true, "placed": false}}],
  "events": [{"step": 40210, "relation": "on_lattice(b2_2,…)", "holds": true, "mark": "execute"}],
  "beliefs": {"wrong": 0, "max_position_error_m": 0.0031}, "safety_violation": null,
  "roboloop": { "adapter": "apex_mr_lego@0.1", "stages": {"assign": 0, "execute": 0}, "plan_wall_s": 211.4,
                "tainted": false, "log_tail": "…",
                "adapter_metrics": {"makespan_s": 402.7, "app_reported": {"adg_post_makespan": 402.0}} } }
```
For Nav2, `adapter_metrics` would be `{path_length_m, time_to_last_wp_s, min_clearance_m}`. `app_reported` values (e.g. parsed from APEX `progress.csv`) are labelled and never used for scoring.

**Ledger row** (superset of rah's `time, run, rig, task, split, app_digest, note, succeeded, mean_progress, episodes, outcomes`):
```json
{ "...rah fields": "…", "app_digest": "sha256:<git tree+dirty diff>", "app_commit": "a1b2c3d",
  "build_digest": "sha256:…", "world_digest": "sha256:…", "adapter": "apex_mr_lego@0.1", "task_digest": "sha256:…",
  "scenarios": ["cliff-d1","cliff-d2","cliff-d3"], "evaluator_version": "0.1.0", "toolchain": "jazzy/gz-harmonic",
  "tainted": false, "verify_quota_left": 4 }
```

**Agent CLI** (generic; the adapter is chosen by the rig). Exit status is non-zero on failure. Output is rah-style summary lines plus a `report:` path.
```text
roboloop doctor  [--rig R]            # ROS/sim/colcon, adapter installed, world overlay built, domains free
roboloop probe   --rig R              # app-visible interfaces (adapter.devices)
roboloop build   [--app DIR]          # colcon overlay per worktree; failure -> ledger row outcome=build_failed
roboloop run     --rig R --task T [--scenarios id..] --note "…"    # dev only; sealed ids rejected
roboloop verify  --rig R --task T --note "…"    # held-out; clean tree required; rate-limited per app_digest
roboloop report  RUN [--episode id]   |  roboloop replay RUN --episode id  |  roboloop ledger [--tail N]
roboloop adapter list|check NAME      # adapter conformance tests against a fake graph
```

## Repo layout (`~/Developer/Roboloop`)

```text
README.md  pyproject.toml  plans/  reference/rah/              # existing
roboloop/            # core orchestrator (no rclpy): cli, orchestrator, backend_client (rah protocol 1),
                     #   build, digest, ledger, summary, sealed, audit, scenarios (seeding, split, freeze)
backends/ros2/roboloop_world/   # core backend (rclpy): server, supervisor, domains, simdriver/{gz_harmonic,freerun},
                                #   entity_store, extractors/{gz_model_pose,gz_link_pose,gz_joint_state,contacts},
                                #   proxies, recorder, adapter_api.py (ProjectAdapter, TaskAdapter, LaunchSpec)
evaluator/roboloop_eval/        # core predicate engine, temporal combinators, report builder, belief scoring
adapters/
  apex_mr_lego/      # adapter #1: adapter.py, arbiter.py, lego_geometry.py, task_lego_assembly.py,
                     #   world/roboloop_apex_cell/ (ament pkg: launch, sdf, snapshot), rigs/, tasks/, scenarios/dev/
  nav2_waypoints/    # adapter #2 skeleton: adapter.py, task_waypoints.py, world/roboloop_warehouse/, rigs/, tasks/
schemas/             # JSON Schema: rig, task, scenario, app manifest, report, ledger (shared by all adapters)
shims/step_until_done.py        # rah conformance app
tests/               # protocol conformance, predicate engine, sealing, digest, adapter conformance kit
runs/                # gitignored: <run>/report.json, episode-<id>/{trace.jsonl,bag/,logs/,kit/,app_out/}, ledger.jsonl
```
Adapters are installed as Python packages exposing the `roboloop.adapters` entry point. Their world packages are built once into `~/.roboloop/world_ws/<adapter>`, which is read-only to the agent.

## Open questions

1. **Who owns MoveIt config / Nav2 params?** Proposal: the app owns them, but the robot description, controller limits and sensor models stay world-owned. The evaluator checks real clearance, so the agent loosening planning collision models cannot hide contact.
2. **APEX `kit_dir` adapter commit vs a zero-change fake ament prefix.** The commit needs human approval because it touches APEX-MR.
3. **Arbiter rules with no gripper signal.** APEX attach is implied by activity type (`lego_node.cpp` ~642–909). Should the generic app contract offer optional `/roboloop/grasp|release` services so adapters stop inferring intent?
4. **Non-Gazebo sims** (Isaac, MuJoCo-ROS). Is `SimDriver` with `start_paused/step/now` plus extractors enough, or do some sims need a free-run driver with sim-time budgets only?
5. **Perception-driven tasks.** Should rendered sensors stay in the world tier with noise models owned by the adapter, and should the core gain an `entity_visible(e, sensor)` predicate for perception claims?
6. **Multi-robot.** One domain A shared by all robots, with namespaces (simplest), or per-robot domains with a privileged router? Proposal: shared A, namespaced, decided by the rig.
7. **Warm reset as an adapter capability, and assign-stage caching** by `(build_digest, scenario_id)`.
8. **Hard isolation in v2.** SROS2 on E or network namespaces, given that controller managers inside the sim process force sim and app to share domain A.
