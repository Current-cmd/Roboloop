# 04 - Simulation and execution infrastructure

Angle: how Roboloop turns one code change into many cheap, isolated, reproducible episodes,
for any ROS 2 project and any simulator. The infrastructure is generic: a **sim backend**
interface and a **project profile**. APEX-MR (dual GP4, MoveIt 2, ros2_control, Gazebo Harmonic) is
the first profile, and all of its figures are measured on this host (i7-8750H, 6 cores / 12 threads, 31 GB RAM,
GTX 1060 6 GB, 800 GB free disk, nvidia-ctk installed).

## Summary

1. **Generic core, pluggable edges.** The episode runner, isolation, recording, ledger keys and CI know nothing about robots or simulators. Simulator backends (`plan-only`, `mock-r2c`, `gazebo`, then `mujoco` and `isaac`) and project profiles (APEX-MR first) plug in through two small contracts.
2. **Four fidelity tiers, the same for every project.** T0 plan-only, T1 mock ros2_control, T2 physics sim (any backend), T3 hardware. A profile declares which tiers it supports and the entrypoint for each.
3. **Separate planning from execution through a plan-artifact cache** keyed by a code digest. Execution tiers replay the cached plan. For APEX-MR that skips about 50 s of planning per execution episode.
4. **One container per episode**, `--network none`, with a unique `ROS_DOMAIN_ID` and a backend isolation key (`GZ_PARTITION` for Gazebo). Relaunch fully for every episode. MCAP plus a manifest for every episode.
5. APEX-MR on this host: about 8 to 10 min per agent iteration (T0 plus a T1 smoke test), and a T2 nightly run over held-out seeds on a self-hosted runner.

## Architecture: core, backends, profiles

```text
 scheduler ── episode spec (profile, tier, backend, seed, code digest)
     │
 episode runner (generic)      ── allocate ids, container, readiness, watchdog, recorder, harvest
     ├── SimBackend   (per simulator)  ── how to start, isolate, clock, reset, expose ground truth
     └── ProjectProfile (per project)  ── what to launch, seeds, plan artefacts, topics, outcomes
     │
 episode dir: bag.mcap, artefacts/, episode.json  ──> evaluator (doc 03), ledger (doc 01)
```

### SimBackend interface

A Python class in Roboloop, or an executable that speaks JSON lines over stdin and stdout, as rah does. It runs on the host and
controls one episode container. Operations:

| Op | Returns or does |
|---|---|
| `describe()` | name, version, fidelity statement, `clock` (`wall` or `sim`), `max_rtf`, `reset_modes` (`relaunch`, `in_place`), `needs_gpu`, isolation env keys, ground-truth streams offered |
| `container_spec(profile, episode)` | image layers or variant, env vars (isolation keys, headless flags), mounts, CPU, RAM and GPU request |
| `world(profile, episode)` | backend-specific world asset, with seeded perturbations applied (SDF for Gazebo, MJCF for MuJoCo, USD for Isaac). Nothing for T0 and T1 |
| `bringup_cmd()` / `ready_probe()` | sim process command (`gz sim -s -r --headless-rendering`, a MuJoCo ros2_control node, `isaac-sim.sh --headless`); probe for `/clock` advancing plus the backend services |
| `ground_truth()` | publishes normalised privileged topics under `/roboloop/gt/*`: `entities` (TFMessage of entity poses in the world frame), `contacts` (optional), `clock`. The evaluator consumes only these, never backend topics |
| `reset(mode, seed)` | `relaunch` (always supported). `in_place` is optional and per backend (`set_pose` plus a world reset) |
| `teardown()` | stop the sim, flush its logs |

Backends planned:

| Backend | Tier | Clock / speed | Isolation key | Ground-truth source | GPU | Status |
|---|---|---|---|---|---|---|
| `plan-only` | T0 | wall | none | plan artefacts only | no | first |
| `mock-r2c` | T1 | wall, 1x (`ros2_control_node` loop) | none | `/joint_states` (perfect tracking) | no | first |
| `gazebo` (Harmonic, gz-sim 8) | T2 | sim, RTF set by `real_time_factor` (0 = unthrottled) | `GZ_PARTITION`, `GZ_IP=127.0.0.1` | `gz-sim-pose-publisher-system` plus `contact` system through `ros_gz_bridge`, remapped to `/roboloop/gt/*` | only for rendering sensors | first |
| `mujoco` | T2 | sim, usually many times RTF with no rendering | none (in-process) | a small node reading `mjData` (xpos, contacts) | EGL only for cameras | second (`mujoco_ros2_control` hardware plugin) |
| `isaac` | T2 | sim, PhysX | `ROS_DOMAIN_ID` only | OmniGraph ROS 2 bridge publishers | **RTX required, so not on a GTX 1060**; a remote or cloud runner | later |

The fidelity statement goes into every manifest and report, as in rah. A pass on `mock-r2c` is never
reported as "passes in simulation".

### ProjectProfile contract (what a project must provide to plug in)

A `roboloop.yaml` in the project, or kept in Roboloop for third-party code:

- **Build:** the workspace packages, the base image or Dockerfile target, the colcon args, and the rosdep skip keys.
- **Entrypoints per tier:** command templates with placeholders `{seed} {output_dir} {use_sim_time}
  {headless} {plan_dir} {world}`. Each must run with no GUI, exit by itself when done, and return a
  meaningful exit code. Planning and execution should be separate entrypoints, or one entrypoint with a replay flag.
- **Readiness checks:** controllers expected active, nodes, services, actions.
- **Plan artefacts:** the paths a planning run produces and an execution run consumes. **Digest globs** split the
  code into `planning`, `execution` and `config`, which drives the cache.
- **Seed injection:** which parameters take the seed, and a determinism level declared as `exact`,
  `tolerance`, or `statistical`.
- **Scene and perturbation hooks:** the entities to track (names, mesh or primitive), their initial
  poses, perturbation ranges, and per-backend world templates or a converter (URDF plus scene, then SDF, MJCF or USD).
- **Reset hook (optional):** a command or service for in-place reset. If it is absent, the runner relaunches.
- **Recording:** the topics with rates or throttles, plus which topic or file signals progress (for the stall
  watchdog) and completion.
- **Ground-truth mapping:** which sim entities match which task objects, so `/roboloop/gt/entities` uses
  task names.
- **Budgets:** expected planning time and execution duration per task. The timeouts are multiples of these.
- **Resources:** cores, RAM and GPU per episode, per tier.

## Fidelity tiers

| Tier | Detects (generic) | Cannot detect | APEX-MR entrypoint | APEX-MR cost per episode |
|---|---|---|---|---|
| T0 plan-only | build or launch breakage, planning failures and timeouts, IK and collision infeasibility in the planning scene, plan quality metrics, offline trajectory audit (limits, self-collision) | anything at run time | `lego.launch.py use_rviz:=false benchmark:=true seed:=N` (`fake_move` default; returns before `execute(adg)`) | about 15 s bringup plus about 50 s plan, so 1.1 min, about 1.5 cores |
| T1 mock-r2c | executor logic, action and controller acceptance, start-state tolerance, sequencing, attach/detach in the planning scene, stalls and freezes, makespan | dynamics, tracking error, sim-clock effects, object physics | `load_adg:=true shutdown_on_exit:=true use_rviz:=false` on cached `adg.txt` | about 15 s plus about 180 s exec plus 5 s, so 3.4 min (wall-locked), about 1 core |
| T2 physics | T1 plus tracking under physics, sim time, sim service paths, ground-truth object state, contacts and drops (when objects are dynamic), perception (with rendering) | real actuator dynamics and latency, unmodelled contact (for example press-fit) | `dual_gp4_gz.launch.py` server-only plus `load_adg:=true use_sim_time` | about 25 s plus 180/RTF s: 3.6 min at RTF 1, 1 to 1.5 min at RTF 4 to 8 if stable, about 2 cores |
| T3 hardware | the truth | scale, automatic reset | profile hardware entrypoint (APEX-MR: MotoROS2 or yk_tasks port, pending) | manual |

Policy (generic): T0 runs on every change across all dev seeds. T1 runs on every change that touches `execution` globs, plus a
one-seed smoke test otherwise. T2 runs nightly, on demand for sim or clock code, and as a gate before promotion. T3 is manual, after T2 passes the held-out seeds.
On a sim-clock backend, T2 can beat T1 on time. Once a backend's RTF above 1 has proven stable,
`T2-fast` can replace T1 for that profile.

APEX-MR specifics that limit T2 today: the bricks are **static, visual-only** models teleported through
`/world/default/set_pose`, and the table has no collision geometry. So Gazebo adds sim-time and `set_pose` coverage, but
no brick physics. Dynamic bricks would come later, as T2b on Gazebo or MuJoCo.

## Speed levers

- **Headless always.** The profile entrypoints take `{headless}`. Backends run without a GUI (`gz sim -s`,
  no MuJoCo viewer, `--headless` for Isaac). No RViz and no `DISPLAY` in episode containers.
- **Plan-artifact cache.** `plan_key = sha256(planning globs + config globs + task inputs + planning
  params + seed + image digest)`, stored in `cache/plans/<plan_key>/`. Execution episodes wait on the T0 run
  that produces their plan (a dependency edge in the scheduler). For APEX-MR the plan is `adg.txt` (1.4 MB, a Boost
  archive, so the ADG class files are in the `planning` globs) plus `full_solution.csv` and `progress.csv`.
- **Faster than real time.** Backends declare `max_rtf`. The runner overlays the world: Gazebo
  `<real_time_factor>` set to 0 or a fixed cap and `max_step_size` from 1 ms up to the controller period (APEX-MR: 100 Hz,
  so try 2 to 5 ms). MuJoCo `timestep` with unthrottled stepping. Each episode measures and records RTF. **Precondition (a
  profile audit item):** project code must use the ROS clock, not the wall clock, for sleeps and timeouts under
  `use_sim_time`. APEX-MR fails this today: `apex_mr::sleepSec` is `rclcpp::sleep_for`, and the
  `ServiceClient::call` timeouts use wall time.
- **Wall-locked tiers do not speed up.** Do not speed up `mock-r2c`. Never scale velocities to gain speed.
- **Parallel episodes**, with the cost model below. **Warm images**: no rosdep or colcon at episode start, and Release builds.

## Episode lifecycle

The runner is generic. The timeouts are multiples of the profile budgets. Every timeout gives a classified
outcome (`infra_timeout`, `plan_timeout`, `exec_timeout`, `exec_stall`, `crash`), never a hang.

1. **Allocate** (under 1 s): take a slot, then `ROS_DOMAIN_ID` (1 to 100), then the backend isolation key (for example
   `GZ_PARTITION=rl-<id>`). Create `runs/<change>/<episode>/{artefacts,bag}`.
2. **Resolve the plan** (under 1 s): on a cache hit, mount the plan read-only at `{plan_dir}`. On a miss, depend on the T0 episode.
3. **Prepare the world** (5 s): `backend.world()` applies the seeded perturbations from `episode_seed` (a counter-based RNG).
   The values go into the manifest. Project code never sees the episode seed, only its own planning seed.
4. **Start the container** (5 s): `docker run -d --init --network none --ipc private --cpuset-cpus=..
   --memory=.. --pids-limit=2048 --read-only` (writable `artefacts/`, `bag/`, tmpfs `/tmp`, `~/.ros`, `~/.gz`),
   `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, loopback-only `CYCLONEDDS_URI`, label `roboloop.episode=<id>`.
5. **Bring up** (60 s T1, 90 s T2, 180 s for Isaac): the backend sim first, then the profile bringup. A readiness probe
   checks the profile list plus the backend list (APEX-MR: 3 active controllers, `/move_group`, and in T2 `/clock`
   advancing and `set_pose` present). A miss gives `infra_timeout`, with one retry, and the ledger counts it as infra, not code.
6. **Start the recorder** (10 s): `ros2 bag record -s mcap --storage-preset-profile zstd_fast` with the
   profile topics plus `/roboloop/gt/*`. Wait until it has subscribed.
7. **Run**: planning budget `3 x expected`. Execution budget `1.5 x expected / RTF + 30 s`. A **stall
   watchdog** reads the progress signal in the profile (default: no joint moves more than 1e-3 rad for 20 s of
   sim time while work remains), and an early stall kills the episode.
8. **Finish** (15 s): when the entrypoint exits, SIGINT the recorder, then the launch, then wait 10 s, then SIGTERM, then `docker kill`.
9. **Harvest** (10 s): `ros2 bag reindex` if needed. Copy the artefacts and logs, write `episode.json`, and hand off to the evaluator.
10. **Reap** (5 s): `docker rm -f` by label. A janitor every 60 s kills `roboloop` containers past their deadline plus
    120 s. Containers end the zombie problem (`ros2 daemon`, `gz`, `ruby gz`, `rviz2` cannot outlive their container).
    In native dev mode, the runner uses `setsid` plus a process-group kill, then `ros2 daemon stop`, then a partition-scoped `pkill`.

## Parallelism and isolation

- **One episode per container**, as the generic default. `ROS_DOMAIN_ID` plus a backend key alone isolates the
  network but not `/tmp`, `~/.ros`, `~/.gz`, shared memory, stray processes or hard-coded output paths
  (APEX-MR writes to `~/ros2_ws/apex_outputs` by default). Keep the domain ID and partition inside containers anyway,
  as a second layer for `--network host` debugging. A backend that needs host networking (Isaac livestream)
  declares that, and gets a host-unique domain ID.
- **Cost model:** each profile declares cores, RAM and GPU per tier, and the scheduler bin-packs onto the host minus
  2 reserved threads. **Never oversubscribe** where planners have wall-clock time limits (OMPL `planning_time_limit`,
  shortcut times): contention gives worse plans, which reads as a regression. Record the cpuset and load average in the manifest.
- **APEX-MR on this host** (10 usable threads): T0 4 in parallel (about 1.5 to 2 cores, about 1.5 GB each), T1 6 to 8 (about 1 core,
  about 1.2 GB), Gazebo T2 3 to 4 at an RTF cap of about 4 (about 2 cores, about 2 GB).
- **GPU:** a headless backend with no sensors does not render, so do not use `--gpus`, and driver problems cannot fail runs. With
  rendering sensors (Gazebo ogre2 EGL or MuJoCo EGL), about 300 to 600 MB of VRAM each, so 3 to 4 servers on the 1060. Isaac Sim
  needs an RTX GPU, so on this host it is a remote runner.

## Determinism and reset

- **Generic rule:** the profile declares a determinism level. The runner checks it nightly (the same seed
  twice). `exact` compares artefact hashes, `tolerance` compares trajectories to within epsilon, and `statistical` compares distributions over N seeds.
  Scores always use tolerances, never bit equality.
- **Backends:** Gazebo (DART) and MuJoCo are deterministic for an identical step sequence. The ROS side (message
  arrival, executor scheduling, wall-clock sleeps) is not, so expect timing jitter of a few milliseconds. PhysX on the GPU (Isaac) is
  not deterministic across runs unless pinned to the CPU.
- **APEX-MR audit findings:** (1) `ompl.planner_configs.RRTConnect.seed` in `lego.launch.py` is not an
  OMPL or MoveIt parameter. `ompl::RNG::setSeed(seed)` has to be called once, early in `main()`. (2) RRTConnect with a
  5 s **time** limit varies with the iteration count anyway, so the level is `statistical` unless planning is limited by iterations.
  (3) The shortcutter and TPG use `srand` and `mt19937(seed)`, which is fine with `parallel:=false`. Run determinism checks that way.
  (4) MILP (CBC): pin `threads=1` and cache the steps output by digest.
- **Seed sets:** dev and held-out seeds come from the task spec (rah pattern). The ledger records which set was used.
- **Reset: full relaunch by default.** An in-place reset needs the backend's object reset, a controller and hardware-component
  reset, cleared planner and planning-scene state, and a project-process restart anyway. For APEX-MR it saves
  about 15 s of 200 s (7 %) and risks leaking state, which is the bug class Roboloop exists to catch (bricks left attached).
  `in_place` is allowed only when both the backend and the profile declare it, and only for short episodes.

## Recording

One MCAP (`zstd_fast`) per episode, plus artefacts and a manifest.

- **Always recorded by the core:** `/roboloop/gt/*` (entities at 20 Hz, contacts as events, `/clock` throttled to 10 Hz),
  `/joint_states`, `/rosout`, `/controller_manager/activity` (or periodic `list_controllers` snapshots
  in the manifest), action `status` topics for every `FollowJointTrajectory` controller.
- **Profile topics:** for APEX-MR, `/<arm>_controller/controller_state` (100 Hz, about 10 MB zstd per 180 s; throttle
  to 20 Hz if needed), `/attached_collision_object`, `/collision_object` and `/monitored_planning_scene` (the attach/detach
  timeline), `/execute_trajectory` action status, and `set_pose` calls through service introspection (needs
  `configure_introspection` in `lego_node`, otherwise inferred from ground-truth poses).
- **Excluded:** `/tf` (rebuildable from joint states plus the URDF), raw 1 kHz `/clock`, visualisation markers, and camera images
  unless the evaluator needs them (then store them as compressed images at a low rate).
- **Size (APEX-MR):** about 10 to 25 MB MCAP plus about 2 MB of artefacts per episode, so about 0.4 GB per change at 16 episodes. Keep failed episodes 30
  days and passing ones 7. Ledger rows are kept forever.
- **Manifest `episode.json`:** profile, backend name, version and fidelity statement, image digest, git SHAs,
  code digest, `plan_key` and cache hit, tier, seed, seed set, perturbations, launch args, world hash,
  RTF achieved, cpuset and load, step timestamps, exit codes, outcome class. A T1 or T2 replay is a re-run from the plan
  artefact plus the manifest. MCAPs open in Foxglove.

## CI

- **A self-hosted runner per GPU or CPU class** (labels `roboloop`, `cpu-6c`, `gpu-1060`, and later `gpu-rtx`
  for Isaac). There is one runner process per host, and the Roboloop scheduler fans out inside the job. GitHub-hosted runners only
  build and lint (4 vCPU, multi-GB images rebuilt each time).
- **Every agent iteration** (local, not through GitHub): incremental build (0 warnings is a gate for APEX-MR),
  unit tests, T0 on 4 dev seeds, then T1 on 1 to 4 seeds.
- **Every PR:** the same, on a sealed image tagged with the code digest.
- **Nightly:** T0 on all dev and held-out seeds, T1 on 8, T2 per configured backend on the held-out seeds, and the
  determinism check. Failed MCAPs are uploaded as artefacts.
- **Promotion:** T2 passes all held-out seeds on 2 consecutive nightly runs, on every backend the profile marks as `gating`.
- CI and agents share the plan cache and ledger keys, so no digest is planned twice.

## Containers

Generic layout: a **base image per backend** plus a **profile layer**.

1. **Base images** (multi-stage, from `ros:jazzy-ros-base`): `roboloop/base` (cyclonedds,
   `rosbag2-storage-mcap`, ros2_control and controllers, the readiness and recorder tools). `roboloop/gz` adds `ros-jazzy-ros-gz` plus
   `gz-ros2-control` with no GUI. `roboloop/mujoco` adds MuJoCo plus `mujoco_ros2_control`. `roboloop/isaac` uses the NVIDIA
   Isaac Sim container as its base. `QT_QPA_PLATFORM=offscreen` as a guard. Each also has a `dev` target that adds RViz and the GUIs for people.
2. **Profile layer** (APEX-MR): based on `docker/Dockerfile`, with these changes: move `FROM osrf/ros:jazzy-desktop-full`
   to `roboloop/gz` (saves about 2 GB and the X11 surface; MoveIt goes in this layer); split into `deps` (apt plus rosdep
   on package.xml only, as now), `build` (colcon Release, ccache) and `runtime` (`install/` only) stages; use a non-root user (today
   outputs are owned by root on the host); set `RMW_IMPLEMENTATION`; keep `--skip-keys mock_components` and its comment.
   `launch.sh` (`--network host`, fixed `--name`, X11) stays as the interactive dev path. Episodes use the runner.
3. **The profile's launch files must run server-only.** `dual_gp4_gz.launch.py` passes `-r -v 2 <world>`, which
   also starts the GUI. It needs a `headless` argument that sets `-s -r --headless-rendering`, and a `world` override
   (the runner supplies the overlay world). That change belongs in Robot_Digital_Twin, outside Roboloop.
4. **NVIDIA:** this is a runtime flag, not an image variant (the toolkit injects the driver). Pass `--gpus device=0` only when
   `backend.needs_gpu` or the profile asks for rendering sensors.
5. **Build cache:** `buildx --cache-to/--cache-from type=local,mode=max`, `RUN --mount=type=cache` for apt and
   ccache. Base images are rebuilt weekly and pinned by digest in the manifest.
6. **Inner loop without image builds:** one `dev` container per agent worktree with a persistent `build/`
   volume (incremental `colcon build --packages-select`, about 1 min). Its `install/` is mounted read-only into the episode
   containers. Build a sealed image per digest only for PR and nightly runs.

## Cost estimates (minutes per change; APEX-MR cliff on this host)

| Stage | Episodes | Per episode | Parallel | Wall time |
|---|---|---|---|---|
| Incremental build | 1 | 1 to 2 | n/a | 1.5 |
| T0 dev seeds | 4 | 1.1 | 4 | about 1.5 |
| T1 smoke (plan-cache hit) | 1 to 4 | 3.4 | 4 | about 3.5 |
| Evaluator plus ledger | n/a | under 0.5 | n/a | 0.5 |
| **Inner loop, execution change** | | | | **about 7 to 8** |
| Inner loop, planning change (T1 waits on T0) | | | | about 8 to 10 |
| Nightly T0 on 24 seeds / T1 on 8 / Gazebo T2 on 8 (RTF 1 or 4) | 40 | 1.1 / 3.4 / 3.6 or 1.3 | 4 / 6 / 3 | about 7 / about 7 / about 11 or about 4 |
| Nightly total with image build plus determinism check | | | | about 35 to 45 |

About 50 to 60 agent iterations fit overnight. The biggest levers: `T2-fast` replacing T1 (once the profile's clock audit
passes) and an offline T0 trajectory audit that rejects changes before T1. A future MuJoCo backend would
probably give the cheapest physics tier (high RTF on CPU), but only once a MJCF of the cell exists.

## Open questions

1. Backend interface form: an in-process Python plugin, or the rah-style JSON-lines executable? The JSON form allows
   non-Python backends and remote runners (Isaac). The Python form is simpler for the first three.
2. Ground-truth normalisation: is `TFMessage` plus a small `Contacts` message enough for the evaluator (doc 03),
   or do we need a Roboloop message package?
3. World portability: maintain per-backend world templates per profile, or generate SDF, MJCF and USD from
   URDF plus a scene description? Generation is the generic route but loses fidelity details.
4. APEX-MR clock audit: the 7 waits and sleeps in `tpg.cpp`, `adg.cpp` and `lego_node.cpp`. These gate `T2-fast`.
5. Who serves `ExecuteKnownTrajectory` in APEX-MR sync mode (`tpg.cpp:2592`)? This affects the readiness probe. `async:=true`
   is only reachable through `HAVE_YK_TASKS` today.
6. Is Gazebo stable with `real_time_factor 0` and a 5 ms step with position interfaces on the GP4's zero-range `fts_tool` joint? This needs a measurement spike.
7. Dynamic objects (APEX-MR T2b): Gazebo detachable joints or MuJoCo welds for grasping. Press-fit is out of reach,
   so the target is drop and knock detection.
8. Contention policy: how should the evaluator treat plan quality from wall-time-limited planners on a loaded host?
9. A second machine, or a cloud RTX runner, for nightly T2 and Isaac, so they do not compete with daytime agent loops.
