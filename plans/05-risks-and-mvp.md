# 05 - Adversarial critique, risks, scope and MVP roadmap

## Summary

1. Worth building as **a small generic core proven on two very different adapters**. Adapter 1 is APEX-MR: dual-arm, MoveIt 2, mock hardware, teleported bricks. Adapter 2 is a Nav2 / TurtleBot3 waypoint mission in Gazebo Harmonic: mobile, physics-simulated, with real sim ground truth. Both stacks are already installed under /opt/ros/jazzy.
2. The biggest technical trap is evaluator independence. On APEX-MR mock hardware, the "ground truth" (planning scene, attach state, `progress.csv`) is written by the code under test. The core must force every adapter to name an independent truth source.
3. The two strategic risks pull against each other. LEGO lock-in comes from building only on APEX-MR. Premature abstraction comes from designing a plugin framework before anything runs. Resolution: the core is only what both adapters use in week 1, and the interface is "a launch plus a bag plus checks", not a simulator abstraction.
4. MVP (about 2 weeks): `roboloop run|verify` with:
   - a ledger keyed by workspace digest;
   - a process-isolated runner;
   - a bag-based check API;
   - generic checks (liveness, action results, protected-config drift);
   - APEX-MR cliff (T1 mock, frozen ADG) and Nav2 TB3 waypoints, both green and both catching seeded bugs.
5. Kill or rethink if adapter 2 needs core changes beyond about 10%, if either adapter's seeded bugs go undetected, or if repeated runs of an unchanged digest disagree more than 5% of the time.

## Verdict

**Build it, as a generic core with two adapters from the start.**

**Audience:**

1. Developers who let coding agents edit ROS 2 stacks (this project first) and have nothing machine-checkable between "it compiles" and "a human watched RViz".
2. Later, possibly, people who want agent benchmarks on real ROS 2 stacks.

**Why two adapters early.** With one adapter, every "generic" decision is untested, and LEGO concepts (bricks, attach/detach, ADG) leak into the schema. A second adapter that shares almost nothing with APEX-MR forces the boundary to be honest. Nav2 differs in each of these ways:

- mobile vs manipulator;
- physics vs teleport;
- BT navigator vs a planner node;
- continuous pose vs discrete assembly steps;
- seconds-long vs minutes-long episodes.

**Why Nav2 TB3 over the alternatives:**

| Candidate for adapter 2 | Pros | Cons | Verdict |
| --- | --- | --- | --- |
| Nav2 + TB3 in Gazebo Harmonic (`nav2_bringup`, `nav2_minimal_tb3_sim`, `nav2_simple_commander`) | Installed. Very different domain. Real Gazebo ground truth (model pose), not teleport. Short episodes (about 30 to 90 s). Rich, well-known failure modes (stuck recoveries, costmap, localisation). Nav2's own system tests are prior art | Gazebo headless startup cost; AMCL and DDS nondeterminism | **Choose** |
| MoveIt 2 Panda pick-and-place | Same stack as APEX-MR, so cheap to write | Too similar: would let manipulation and MoveIt concepts pass as "generic". `moveit_resources_panda` is not installed | Possible adapter 3 |
| rah ARMATURE rigs via their JSON-lines protocol | Already has a privileged evaluator. No ROS | Not ROS 2, so it tests nothing about graphs or DDS. ARMATURE is GPL-3.0 (only safe if loaded at run time from the user's checkout). Duplicates rah | No. At most an import of rah ledgers |

**What is genuinely new.** Each piece exists elsewhere: sim CI, launch_testing, benchmarks. What is new is the combination, aimed at agents and for multi-process ROS 2 graphs:

- an evaluator the agent cannot edit, running in its own process;
- dev/held-out scenario splits;
- a ledger keyed by a digest of the whole workspace, configs included;
- checks against the "quiet" changes agents make (limits, adapters, defaults, swallowed errors).

**Caveats:**

- Upstream moved to VAMP-MR, which drops ROS. APEX-MR is a testbed, not a market.
- The cheapest alternative is a `launch_pytest` per project. Roboloop has to beat that through held-out splits, the ledger, gaming protection, agent-readable reports and reuse across projects. If adapter 2 shares little code with adapter 1, the reuse argument fails.

## Prior art

| Prior art | What it gives | What it lacks for this job |
| --- | --- | --- |
| `launch_testing` / `launch_pytest` | Start a graph, assert on topics, check exit codes | No scenario split or ledger; the test lives in the repo the agent edits |
| `industrial_ci`, build farm, Nav2 system tests (headless Gazebo) | Proven CI pattern for headless sim; behavioural pass/fail | Written for humans, no held-out set, no gaming protection, one project each |
| MoveIt benchmarks, MotionBenchMaker, OMPL Planner Arena | Planning metrics over scene sets | Planning only; never touches execution, attach/detach or multi-arm coordination |
| Autoware `scenario_simulator_v2` | Closest in spirit: scenario files, evaluator, ROS 2 graph under test | Built for driving; heavy; not aimed at agents |
| ManiSkill, RoboCasa, LIBERO, robosuite | Privileged success checks, randomised scenes, held-out splits | The thing under test is a policy, not a ROS 2 codebase |
| rah (reference/rah, Apache-2.0) | The loop: probe, run, verify on held-out seeds; ledger, `claim`/`mark`, replay | Single process, ARMATURE only; split enforced by the API, not isolation; digest covers only the app's `*.py`; its JSON-lines backend protocol does not fit a ROS graph |
| Recent preprints: RAI/rai_bench (ROS 2 + O3DE + MoveIt), ROSTrans, RoboEval, RLE-Bench, Embodied First Exam, EMBOCOACH-Bench, ALRM | The area is active. ROSTrans notes that migration bugs only show at launch time. Some use graders the agent cannot modify | They score models; none is a dev loop for your own stack. Not verified in depth |

Borrow rah's report shape, ledger, digest idea and dev/held-out discipline (Apache-2.0 code, with attribution, never ARMATURE code). Borrow the scenario-file idea from scenario_simulator_v2. Use launch and rosbag2 machinery rather than reinventing them.

## Risk register

L = likelihood, I = impact, ranked.

| # | Risk | L | I | Mitigation |
| --- | --- | --- | --- | --- |
| 1 | **The evaluator is not independent.** APEX-MR mock: poses and attach state come from the code under test. Nav2: `/amcl_pose` and `/odom` are the stack's own beliefs | H | H | The core requires every adapter to declare a `truth_source` that the system under test does not produce. APEX-MR: FK from the pinned URDF on `/joint_states`, plus geometry-checked attach events, against the pinned task JSON. Nav2: the Gazebo model pose (`/world/*/dynamic_pose/info` via `ros_gz_bridge`) against pinned waypoints. Stack beliefs are only compared against truth, like rah's `claim` belief checks |
| 2 | **Premature abstraction.** Designing rig, backend and simulator plugin hierarchies before anything runs; the core becomes a framework nobody uses | H | H | The core has five things: runner, bag recorder, check API, ledger, report. No simulator abstraction: an adapter supplies a launch command and the topics to record. Nothing goes into core unless both adapters call it in week 1 or 2. Core size cap about 1.5k lines through M2 |
| 3 | **LEGO lock-in.** Core types named after bricks, ADGs or arms; reports assume assembly | H (if one adapter) | H | Adapter 2 lands in the MVP, not later. Core vocabulary is restricted to: scenario, episode, check, evidence, metric, truth source, protected files. A CI grep rejects `lego\|brick\|adg\|nav2` inside `core/` |
| 4 | **Slow episodes.** APEX-MR cliff executes in about 175 s plus about 30 s init; Nav2 is about 30 to 90 s plus Gazebo start. Few iterations per hour | H | H | Tiers: T0 static and offline checks in seconds (drift, APEX-MR ADG replay, Nav2 param lint); T1 one dev scenario; T2 held-out at verify only. Reuse a warm sim between episodes where reset is trustworthy (Nav2: teleport the robot and reset AMCL; APEX-MR: a relaunch is safer) |
| 5 | **Nondeterminism.** APEX-MR's OMPL is not seeded (only the shortcutter takes `seed`), and wall-clock budgets (`planning_time_limit`, `adg_shortcut_time`) vary with load. Nav2 has AMCL particles, the Gazebo step timing, and DDS/executor races (the APEX-MR deadlock was one) | H | H | Verdicts are k-of-n. Flake rate is a first-class ledger metric. APEX-MR T1 replays a frozen `adg.txt`. Use CycloneDDS pinned, a unique `ROS_DOMAIN_ID`, and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` |
| 6 | **The evaluator gets gamed.** Agents edit task or waypoint files, lower `vmax` or speed limits, change joint limits, planner adapters or costmap inflation, swallow exceptions, or raise timeouts. The static review saw exactly these | H | H | Scenarios, evaluator and held-out store live outside the agent's worktree, read-only. The digest covers all source packages plus resolved launch args. A generic protected-file drift check runs from an adapter-supplied list (APEX-MR: `joint_limits.yaml`, SRDF, `ompl_planning.yaml`, controllers; Nav2: `nav2_params.yaml` velocity, inflation and tolerance keys). A generic grep flags swallowed errors. A human reviews anything that passes held-out |
| 7 | **Fidelity gap.** APEX-MR bricks are teleported, so no press-fit, slip or force. Nav2 TB3 physics is plausible but idealised (no real wheel slip, perfect lidar) | Certain | M | Each adapter states its fidelity in every report. APEX-MR claims are scoped to "coordination, execution and bookkeeping"; Nav2 to "mission logic and the planning/control stack in an ideal world" |
| 8 | **Adapter 2 becomes a distraction.** Time spent on Nav2 instead of APEX-MR, where the real bugs are | M | M | Nav2 adapter time-boxed to 3 days in the MVP. Use stock `tb3_simulation_launch.py` plus `nav2_simple_commander`, with no custom robot. If it overruns, cut its checks to liveness, goal reached and drift |
| 9 | **Maintenance.** Jazzy, MoveIt and Gazebo drift; renamed topics break checks silently. The APEX-MR Gazebo bringup is still unfinished | M | M | Pin a docker image digest for verify. Each adapter ships a contract test ("these topics and actions exist") that fails with a clear message |
| 10 | **Stuck processes.** Zombie `gz`, `move_group` and shared-memory segments poison later runs | M | M | Each episode runs in its own process group with SIGTERM then SIGKILL and a sweep afterwards; `roboloop doctor` checks for strays |
| 11 | **Held-out leakage.** APEX-MR has only 13 task files, visible in the repo | M | M | Held-out = perturbed instances from private seeds. APEX-MR: plate and base offsets via a `shift_loc.py`-style transform, start-pose perturbations. Nav2: waypoint sets, start poses, obstacle placements |
| 12 | **GPL contamination** from ARMATURE | L | M | Copy only Apache-2.0 rah Python, with attribution. No `backends/armature` code, and Roboloop never loads ARMATURE. A CI grep for ARMATURE identifiers |
| 13 | **The agent edits the harness or skill.** | M | H | The agent has write access only to its worktree. Evaluator digest goes in every ledger entry; a mismatch invalidates the entry |

## Kill criteria and success metrics

**Kill or rethink:**

- **K1 (MVP end):** Recall on known bugs is below 100%. APEX-MR has 2 seeded historical bugs: the default-callback-group client from before 2a8db19, and an ignored execution failure. Nav2 has 2 seeded bugs: an ignored `TaskResult.FAILED` in the mission script, and a narrowed goal tolerance hidden in params.
- **K2 (MVP end):** Verdict flake rate above 5% over 10 runs of an unchanged digest, for either adapter.
- **K3 (MVP end, generality):** Adapter 2 required changes to more than about 10% of core lines, or any domain concept in core. Rethink the boundary before M1.
- **K4 (M2):** An agent using the loop does not fix one real bug faster than a human with RViz, or more than 30% of runs are infra failures.
- **K5 (any time):** Adapter upkeep exceeds about 20% of time for two weeks. Freeze, and fall back to per-project `launch_pytest`.

**Success metrics (in the ledger):**

- seeded-bug recall at least 90% (10 or more mutants per adapter by M2);
- false alarms no more than 5%;
- time to verdict: T0 under 60 s, T1 under 5 min (APEX-MR) and under 2 min (Nav2);
- infra-error share under 10%;
- adapter size: APEX-MR and Nav2 each under about 600 lines, with a new adapter possible in under 2 days by M3;
- core reuse: share of check code that is generic (target over 40%);
- the held-out vs dev gap per change.

## MVP definition (about 2 weeks, agent-assisted)

**"A generic core proven on 2 adapters."** Out of scope: held-out generation, parallelism, APEX-MR on Gazebo, cameras, physics of press-fit.

**Core (`roboloop/core`):**

1. **CLI.** `roboloop run --adapter X --scenario Y --note ...`, `roboloop verify` (MVP: N=3 repeats of dev scenarios plus T0), `roboloop doctor` and `roboloop ledger`.
2. **Runner.** Takes an adapter-supplied launch command. Runs it in a process group with a unique domain id, localhost-only discovery and a hard timeout. Records a bag of adapter-listed topics, then tears down and sweeps.
3. **Check API.** `check(episode) -> {name, passed, evidence: [{t, msg}], metrics}`. An episode = bag path, pinned scenario spec and truth source. k-of-n aggregation.
4. **Generic checks.**
   - Liveness: a stall watchdog over an adapter-named progress signal, plus "episode ended before the timeout".
   - Action results: every result on adapter-listed action topics succeeded, or failures were surfaced, never swallowed.
   - Protected-file drift against a baseline commit.
   - A launch-default diff.
   - A swallowed-error grep over the diff.
   - Build clean (0 warnings).
5. **Ledger.** Fields: time, run, adapter, scenario, split, workspace digest (git tree hashes of the listed repos plus resolved args), evaluator digest, image digest, note, verdict, per-check results.
6. **Report renderer and mutation runner.** The renderer works in rah's `format_summary` style. The mutation runner applies patches in scratch worktrees only.

**Adapter 1: APEX-MR (`adapters/apex_mr`).**

- Launch: `lego.launch.py task:=cliff load_adg:=true use_rviz:=false` against a frozen `adg.txt`.
- Topics: `/joint_states`, controller actions, `/attached_collision_object`, `/monitored_planning_scene`, `/rosout`.
- Checks:
  - attach/detach balance, with nothing attached at the end;
  - attach only within tolerance of the brick (FK);
  - final brick poses from FK plus attach events vs the pinned task JSON;
  - a planning-scene cross-check.
- Protected files as listed in the risk register.
- Mutants: deadlock reintroduction, ignored execute result.

**Adapter 2: Nav2 TB3 (`adapters/nav2_tb3`).**

- Launch: the stock `nav2_bringup tb3_simulation_launch.py headless:=True`, plus a mission script under test (a `nav2_simple_commander` waypoint follower that the agent may edit).
- Truth: the Gazebo model pose via the bridge.
- Checks:
  - every waypoint reached within tolerance, in ground truth;
  - no collision, measured as minimum ground-truth distance to obstacles from the world SDF;
  - the mission script's reported result matches ground truth (a belief check);
  - path-length and time metrics.
- Protected keys in `nav2_params.yaml`.
- Mutants: ignored task failure, sneakily widened goal tolerance.

**MVP acceptance:**

- Both adapters pass 3 of 3 on a clean digest.
- All 4 mutants fail, with the correct check named.
- Every run is in the ledger.
- The core contains no domain words (grep).
- Adapter 2 was added with at most about 10% churn in core.
- Nothing is written outside `Roboloop/runs` and scratch worktrees.

## Milestones (with acceptance criteria)

**M1: Hardened tiers (weeks 3 to 4).**

- T0 offline checks per adapter: APEX-MR ADG replay in virtual time (acyclic, attach/detach paired, every activity reachable); Nav2 param and BT XML lint.
- 6 or more mutants per adapter.
- Flakiness measured and published.
- Accept when:
  - recall is at least 5 of 6 per adapter;
  - known-good digests flag no more than 1 in 20 times;
  - K1 and K2 still hold.

**M2: Held-out scenarios (weeks 4 to 6).**

- The core gets a scenario manifest (id, split, seed, params) and a private held-out store.
- Adapters get generators: APEX-MR plate and base offsets and 2 or 3 more tasks (bridge, stairs_rotated, faucet; tower lacks step files); Nav2 random waypoints, start poses and obstacle spawns.
- APEX-MR Gazebo path once the bringup exists, with ground truth from Gazebo poses and a tracking-error check.
- Accept when:
  - verify runs at least 5 held-out scenarios per adapter, with seeds never printed;
  - an agent fixes one real APEX-MR issue through the loop (K4);
  - mock and Gazebo verdicts agree on known-good runs.

**M3: Parallel worktrees (weeks 6 to 8).**

- One container per worktree, isolated domain id, pinned image, a concurrency cap.
- Ledger merges by digest.
- APEX-MR wall-clock planning budgets pinned with CPU sets, or replaced with iteration budgets.
- Accept when:
  - 4 concurrent runs (mixed adapters) show no cross-talk, checked by an injected spurious topic test;
  - the flake rate under load is not worse than serial;
  - full verify takes under 30 min.

**M4: Adapter 3 as a generality test (weeks 8 to 10).**

- Adapter 3 should come from someone else's stack, or be a MoveIt Panda pick-and-place.
- Accept when:
  - it is written in under 2 days, in under about 600 lines;
  - core changes are 5% or less;
  - adapters 1 and 2 still pass.

## Core vs adapter boundary

| Core (generic) | Adapter supplies |
| --- | --- |
| CLI, run dirs, ledger schema, workspace and evaluator digests, mutation runner | Repos to digest, baseline commits, mutant patches |
| Process-group and container lifecycle, domain isolation, timeouts, bag recording, teardown sweep | Launch command and args, topics and actions to record, readiness condition |
| Check API, k-of-n aggregation, report renderer, fidelity field | Domain checks (attach/detach and brick poses; waypoints and clearance) and the fidelity text |
| Generic checks: liveness/stall, action-result success, protected-file drift, launch-default diff, swallowed-error grep, build clean | Progress signal for liveness, action names, protected-file and key list, default table |
| `truth_source` contract (must not be produced by the system under test) and belief-vs-truth comparison helper | The truth implementation: FK from pinned URDF (APEX-MR), Gazebo model pose (Nav2) |
| Scenario manifest format, dev/held-out store and access rules (M2) | Scenario generators and pinned specs (task JSON, waypoint files, worlds) |

**Rules:**

- The interface is the bag plus pinned specs. There is no simulator or backend protocol: rah's JSON-lines protocol is the wrong shape for a ROS graph.
- Code is promoted into core only when both adapters use it.
- A CI grep keeps domain words out of core.
- Re-evaluate the boundary at adapter 3.

## First-week tasks

1. **Day 1:**
   - Write a `pyproject` with `roboloop/core/{cli,runner,bag,checks,ledger,digest,report}.py` and empty `adapters/apex_mr` and `adapters/nav2_tb3`.
   - Port rah's ledger, digest and summary formatter with Apache-2.0 attribution.
   - Write `LICENSES.md`.
   - Add the core-vocabulary grep test.
2. **Day 1:** Freeze fixtures:
   - cliff's `adg.txt` and task JSON, with sha256 values;
   - Nav2 waypoints YAML and the TB3 world;
   - baseline commits for APEX-MR and Robot_Digital_Twin.
3. **Day 2:** Runner and bag recorder.
   - Generic: launch, wait for readiness, record, timeout, kill, sweep.
   - Prove it on Nav2 first, because it is faster: a headless TB3 run with a stock commander produces a bag.
4. **Day 2 and 3:** Generic checks: liveness, action results, protected-file drift, default diff, swallowed-error grep. Unit-test them on synthetic bags.
5. **Day 3:** Nav2 adapter:
   - the ground-truth pose bridge;
   - waypoint-reached and clearance checks;
   - a belief check of the mission result;
   - the two mutants.
6. **Day 4:** APEX-MR adapter v0: launch the frozen-ADG replay headless; attach/detach balance; nothing attached at the end; the stall watchdog on `/joint_states`.
7. **Day 5:** APEX-MR adapter v1: FK from the pinned URDF, brick-pose derivation against the task JSON, the planning-scene cross-check, and the two historical mutants in scratch worktrees.
8. **Day 5:**
   - Flake baseline: 5 clean runs per adapter, logged in the ledger.
   - Record the core churn caused by adapter 2.
   - Write a short agent rules doc (do not touch `scenarios/` or the evaluator; `run` iterates; `verify` gates) for planner 03.

## Open questions

- APEX-MR `fake_move:=true` is a launch default. Does it short-circuit motion? If so, T1 must set it to false.
- Can the APEX-MR T0 replay link the Boost-serialised `ADG` class without a ROS context, or should it parse `act_graph.txt`?
- Nav2 warm reset (teleport plus AMCL reinit) vs a full relaunch per episode: is a warm reset trustworthy enough for the verify tier?
- Which isolation level does the evaluator get: another Unix user, a read-only docker mount, or only instructions as in rah?
- Should OMPL seeding be added to APEX-MR to make "plan then execute" mode reproducible? That edits the target, so it is the human's call.
- Is cliff's 175 s compressible without hiding races (time scaling can shift the windows the deadlock lived in)?
- Should rah's ARMATURE rigs ever become an adapter? Only via the user's runtime checkout, and probably never, since they test no ROS behaviour.
