# Roboloop: synthesis of the five plans

Sources: `01-architecture.md`, `02-evaluator.md`, `03-agent-workflow.md`,
`04-sim-infrastructure.md`, `05-risks-and-mvp.md` (written by 5 independent planning agents, 2026-12-06).
This document reconciles them into one design and roadmap. Where the plans disagree, the
decision and the reason are stated. The detail lives in the source plans.

## 1. What Roboloop is

A **generic closed-loop development tool for ROS 2 stacks**. A coding agent changes robot code →
Roboloop builds it, runs isolated simulated episodes, and records them → a **non-LLM evaluator**
scores the recordings against task predicates using **independent ground truth** → results go to
an append-only **ledger** keyed by a digest of the whole workspace. Agents iterate on **dev**
scenarios. Acceptance uses **sealed held-out** scenarios that agents can only see as aggregate counts.

**Verdict (05):** worth building. Benchmarks such as RoboEval and rai_bench evaluate agents or
models; none is a dev loop for *your own* ROS 2 stack with a privileged evaluator. It is only
worth it as a **generic core proven on two very different adapters**, not as an APEX-MR tool.

## 2. Core vs adapter (all five plans agree)

| Generic core (no domain words: CI grep for lego/brick/adg/nav2 in `core/`) | Supplied per project/task |
|---|---|
| Episode lifecycle, process-group supervision, timeouts, watchdog (`stalled` when the progress signal stops while the graph is alive) | Launch entrypoints per tier, readiness checks, reset hook (optional) |
| Isolation: container per episode, own `ROS_DOMAIN_ID` + `GZ_PARTITION`, no network | Topics to record, entities that count as task objects |
| Simulator backend interface (plan-only, mock ros2_control, Gazebo Harmonic; MuJoCo/Isaac later) | **Ground-truth extractors** (must not be produced by the code under test) |
| Recording: one MCAP bag + `episode.json` per episode | Task goal compilers, extra predicates, stage definitions |
| Predicate engine + temporal operators, stage/timeline tracking, belief checks | Scenario randomizers (dev/held-out axes) |
| Generic metrics, outcome labels, one report schema, regression gates vs pinned baseline | Belief pairs (what the app claims ↔ ground truth), domain metrics |
| Scenario seeding and sealing, k-of-n verdicts, flake tracking | Seeded mutants (known-bad variants) to validate the evaluator |
| Ledger keyed by a **whole-workspace digest** (C++, launch, config, build), not just `*.py` | Protected-config list (limits, tolerances, adapters, SRDF, Nav2 params) |
| Agent CLI and `roboloop` skill | A project skill with known failure modes (e.g. `apex-mr-motion-planning`) |

**Generic predicate language (02):** `at, in, on, holding, empty, reached, at_rest, no_collision,
clearance_ge, within_limits, completed_within, action_ok` with `final, always, never, eventually,
before, sequence, within, during`. Every metric is tagged **trusted** (measured by the evaluator) or
**self-reported** (app logs). Only trusted signals can gate success.

**Rule against premature abstraction (05):** a module moves into the core only once **both** adapters use it.
Keep the core at about 1.5k lines through M2. Adapter #3 must take < 2 days, ≤ 600 lines, and ≤ 5% core change.

## 3. Decisions on the disagreements

| Topic | Positions | Decision |
|---|---|---|
| Reuse rah? | 01: new orchestrator, speak rah protocol 1 for the world backend; 05: copying rah's Apache-2.0 Python is fine, never ARMATURE (GPL) | **New ROS-native orchestrator.** Reuse rah's rig/task/report/ledger shapes as supersets. rah-protocol conformance (shim app) is an **M2 nice-to-have**, not MVP. Never load or copy ARMATURE code. Reason: rah runs the app in-process, hashes only `*.py`, keeps held-out seeds visible in the task JSON, and has no process supervision (01 §Recommendation). |
| Project config file | 01: `roboloop.app.json` (app) + Python adapter package; 03/04: one `roboloop.yaml` with predicates inside | **Split by trust.** `roboloop.app.yaml` lives in the project repo and is agent-editable: build, launch stages per tier, seed/kit args, artefacts. The **adapter** (predicates, extractors, scenarios, mutants, protected list) lives in `Roboloop/adapters/<name>/`, is human-approved and read-only to the author agent. Reason: 03 and 05 both flag that predicates in the agent's own repo are a conflict of interest. |
| Who drafts predicates for a new project | 03: open | `roboloop init` (run by a **separate onboarding session**, not the author) drafts the adapter. A human approves it after watching replays. Calibrate on the unchanged code before any score counts. |
| Isolation strength | 01: by convention in v1; 03: separate Unix user; 04: container per episode | **MVP:** container per episode + sealed held-out pool outside every worktree + Claude Code deny rules and hooks as early warning. **M3:** separate `roboloop-eval` Unix user. **v2:** SROS2 / network namespaces. Note: gz_ros2_control runs inside the Gazebo process, so the app and Gazebo share a domain (01). |
| Reset | 01: respawn; 04: full relaunch | **Full relaunch per episode** in MVP (simplest, no state leakage). Warm reset is an optional adapter hook later. |
| Determinism | all: OMPL/Nav2/shortcut budgets are wall-clock | Scenarios fix **inputs, not outcomes**. Verdicts are **k-of-n** and the flake rate is tracked. Kill criterion: > 5% verdict disagreement on unchanged code. |

## 4. Fidelity tiers (04), same for every project

| Tier | What | Catches | Cost (APEX-MR, estimated) |
|---|---|---|---|
| T0 | plan-only (`benchmark:=true`) | plan validity, planning time, makespan | about 1.1 min, 4 in parallel |
| T1 | mock ros2_control + replay of cached plan | execution, attach/detach, stalls, ignored failures | about 3.4 min (real-time bound) |
| T2 | physics sim (Gazebo Harmonic headless) | sim time, controllers, poses, collisions | nightly: about 11 min for 8 held-out seeds |
| T3 | hardware | everything else | later |

Agent iteration ≈ T0 + T1 ≈ **8–10 min**, so ≈ 50–60 iterations overnight on this host (GTX 1060).
Isaac Sim needs an RTX GPU: remote runner only.

## 5. Adapters

**#1 APEX-MR LEGO (validation case).** Biggest finding, independently raised by 01, 02, 04 and 05:
**Gazebo is not ground truth for bricks.** `lego_world.sdf` has physics ignored and the bricks are
static, visual-only models moved only by APEX-MR's own `SetEntityPose` calls (`src/lego/Lego.cpp:10-21`).
So:
- The evaluator keeps a **kinematic shadow world**: brick state is driven by the *measured* tool-link
  pose (FK of the pinned URDF on `/joint_states`, or the gz link pose), with grasp/release inferred
  from geometry.
- The adapter serves the teleport service itself and records each call as a **claim**, scored
  against the shadow world (01). No APEX-MR change is needed for this.
- Press force, stud clutch, slip and stability are always reported as **unverified**.
- Controller aborts can't happen (`goal_time: 0`, no per-joint tolerances), so the evaluator measures
  tracking error itself (02).
- `silent_exec_failures` (the app carries on after a failed `execute()`; `tpg.cpp` `moveit_execute`
  returns true) blocks success.

**#2 Nav2 + TurtleBot3 waypoint mission in Gazebo Harmonic (05, adopted).** Already installed
(`nav2_bringup`, `nav2_minimal_tb3_sim`, `nav2_simple_commander`). It shares almost nothing with
APEX-MR: mobile robot, real physics, Gazebo-pose ground truth (never `/amcl_pose` or `/odom`), 30–90 s
episodes. A Panda pick-and-place was rejected as too close to APEX-MR. rah's ARMATURE rigs were
rejected (no ROS 2, GPL).

## 6. Agent workflow (03)

- CLI: `roboloop status | run | report | explain | diff | verify | replay | init`.
  - Compact output: one line per scenario, a report of about 40 lines covering failing scenarios
    and their first anomaly, bounded log/bag slices.
  - Exit code 2 always means an infrastructure error, never a robot failure.
- Roles:

  | Role | Does | Sees |
  |---|---|---|
  | Author agent | edits the app | dev details |
  | Verifier agent | reviews read-only and clears the config/param diff | dev details |
  | Evaluator | scores recordings | everything |
  | Human | approves adapters and gates | everything |

  The author and the verifier see only aggregate counts for held-out scenarios, and verify calls are
  rate-limited and counted.
- Parallel agents: git worktree + colcon overlay + leased domain/partition + per-worktree ledger
  file (rows keyed by digest merge without conflicts). Cross-session headers: `OWN`, `RO`,
  `HANDOFF`, `CLAIM`, `RELEASE`, and `roboloop status` beats chat.
- Guardrails from this project's real incidents:

  | Incident | Guardrail |
  |---|---|
  | replay freeze | stall watchdog |
  | stale "package missing" claim | environment facts must cite a check < N minutes old |
  | "done" without running the sim | Stop hook requires a passing ledger row for the current digest |
  | silent default and limit changes | mechanical param/config diff the verifier must clear |

## 7. Roadmap

**MVP (≈ 2 weeks): generic core proven on 2 adapters (05).**
- Core: `run`/`verify`, per-episode container runner, MCAP recording, predicate engine with the
  generic checks (liveness/stall, action results, protected-config drift), ledger with whole-workspace digest.
- APEX-MR: cliff task at T1 (mock hardware), replaying a frozen `adg.txt`, scored against the
  kinematic shadow world.
- Nav2: stock headless TB3 sim + a waypoint mission script the agent may edit.
- **Acceptance:** both adapters pass a clean baseline **3/3**, and the evaluator catches **4
  reintroduced bugs** with the right label:
  1. APEX-MR default-callback-group replay freeze
  2. APEX-MR ignored execute result
  3. Nav2 ignored mission failure
  4. Nav2 quietly widened goal tolerance

**M1:** T0 offline checks per adapter. ≥ 6 seeded mutants per adapter (02 lists 12 for APEX-MR,
5 for Nav2). Evaluator unit tests on synthetic traces. Re-scoring a recording is deterministic.
**M2:** sealed held-out scenarios from private seeds; APEX-MR at T2 Gazebo once the headless launch
exists; rah-protocol conformance shim; **one real bug fixed by an agent through the loop**.
**M3:** parallel worktrees/containers; separate evaluator Unix user; nightly T2 CI on a self-hosted runner.
**M4:** adapter #3 (e.g. MuJoCo or a perception task) within the generality budget.

**Kill criteria (05):**
- the evaluator misses any seeded bug
- more than 5% verdict disagreement on unchanged code
- adapter #2 forces more than about 10% core churn, or any domain word into the core
- no agent fixes a real bug through the loop by M2
- keeping adapters working takes more than about 20% of time for 2 weeks

## 8. APEX-MR findings to act on (outside Roboloop)

Found by the planners from reading the code. Not fixed. Owned by the APEX-MR codebase:
1. **The OMPL seed is never applied.** `ompl.planner_configs.RRTConnect.seed` isn't a real parameter.
   Call `ompl::RNG::setSeed` in `lego_node` `main()` (04, matches verifier m9).
2. **Wall-clock waits** (`apex_mr::sleepSec`, `ServiceClient` timeouts) block faster-than-real-time
   Gazebo. Use the node clock (04).
3. **`dual_gp4_gz.launch.py` always starts the GUI.** Add `headless:=true` (server only) and a world
   argument (04, Robot_Digital_Twin).
4. **`move_group->execute()` result ignored** (`tpg.cpp`). Propagate it (02, verifier m6).
5. **Hard-coded task/config paths** in both launch files block scenario injection. Add a `kit_dir`
   launch argument (01). **Needs your approval** (touches APEX-MR). The fallback is a fragile
   share-directory overlay.
6. Correction to 05's open question: `fake_move:=true` only affects the per-step execution during
   planning. The final execution of the full plan, and every `load_adg:=true` replay, really execute
   (observed: about 176 s of execution on mock hardware). The runner should still set it explicitly.

## 9. Decisions needed from you

1. Approve the **split config** (agent-editable `roboloop.app.yaml` vs human-approved adapter in Roboloop).
2. Confirm **adapter #2 = Nav2/TurtleBot3** waypoints.
3. Approve the **`kit_dir` launch arg** in APEX-MR (and whether to do the APEX-MR fixes 1–4 first).
4. Language: Python core (matches rah, rclpy, MCAP tooling). Assumed, not debated by the plans.
5. Start MVP week 1 (05 has a day-by-day list) once 1–3 are decided.

## 10. Decisions taken (2026-12-07)

1. **Split config approved:** agent-editable `roboloop.app.yaml` in the project repo, human-approved adapter in `Roboloop/adapters/<name>/`.
2. **Adapter #2 = single-arm MuJoCo pick-and-place through a ros2_control bridge** (replaces Nav2/TurtleBot3 in §5 and §7): real contact physics, MuJoCo-state ground truth, no MoveIt.
3. **APEX-MR:** add `kit_dir` and fix the OMPL seed now; fix the ignored `execute()` result and keep the old behaviour as a mutant; wall-clock waits and headless Gazebo wait for M2.
4. **Python core** confirmed.
