# 03 — Coding-agent workflow, skills and multi-agent coordination

Angle: how Claude Code sessions drive Roboloop on **any ROS 2 project**, who may see and change
what, how several agents share one machine, how a new project is onboarded, and which skills
teach the procedure. APEX-MR (dual-arm LEGO assembly, Jazzy/MoveIt 2/Gazebo Harmonic) is the
worked example. Nothing in the core loop, CLI, roles or `roboloop` skill is specific to it.

## Summary

1. **The loop.** It is rah's loop moved onto a ROS 2 graph: `status → run (dev) → read report → change one thing → run → verify (held-out)`. Every step goes through one generic CLI, `roboloop`. Default output is about 40 lines and points to slices of deeper artifacts.
2. **Adapters.** Project knowledge lives in a per-project **adapter**: `roboloop.yaml` plus a small predicate/probe module, plus a **project skill** such as `apex-mr-motion-planning`. `roboloop init` drafts the adapter by discovering launch files, topics, services and ground-truth sources. A human approves the predicates before any score counts.
3. **The evaluator.** It does not use an LLM. It runs as a separate Unix user, reads held-out scenarios the author cannot open, builds from a commit rather than the working tree, and returns only aggregates to the author. Claude Code hooks and permission rules give early warnings; OS permissions do the enforcing.
4. **Roles.** The author changes code. A read-only adversarial verifier audits diffs and claims. The evaluator measures. The human owns scenarios, predicates, the evaluator and merges. Parallel agents get worktrees, a leased `ROS_DOMAIN_ID` and `GZ_PARTITION`, and ledger shards that merge by digest.
5. **Guardrails.** Each targets a real failure on the APEX-MR port. A generic liveness watchdog catches the freeze. Fresh-evidence rules catch stale claims. A Stop hook blocks "done" until the current digest has a sim-executed ledger row. A behaviour diff catches silent drift.

## Loop and CLI

### The loop (author agent)

```text
roboloop status              # fresh facts: project, digest, build state, lease, last ledger rows
  └─ edit code (one hypothesis)
roboloop run --note "..."    # build + dev scenarios in sim, score, append ledger
roboloop report | explain    # L1 summary; L2 drill-down around the first anomaly
roboloop diff [base]         # code + behaviour + outcome diff vs a base digest
  └─ repeat until dev passes; then
roboloop verify              # held-out gate via evaluator service; aggregate only
```

### Commands (all project-agnostic; the adapter supplies the specifics)

| Command | Does | Output budget |
| --- | --- | --- |
| `roboloop init [--from-launch ...]` | Onboard a new project: discover, then draft adapter and project-skill stub (see Onboarding) | report of findings |
| `roboloop doctor` | Toolchain + adapter `requires:` (apt/ros packages, sim) re-queried every call, never cached | 15 lines |
| `roboloop status` | Prints digest, branch, build freshness, lease, last 5 ledger rows. Every fact has `checked_at` | 20 lines |
| `roboloop build` | Runs `colcon build --packages-up-to <adapter.packages>` in the worktree overlay; fails on new warnings if the adapter sets `warnings: error` | 10 lines |
| `roboloop run [--scenarios dev\|ids] [--seeds] --note` | Builds, then gives each scenario a fresh sim: launches it, records a bag, scores with predicates and appends the ledger. It cannot read held-out scenarios | 1 line/scenario + 5 |
| `roboloop report [run]` | L1 report | ≤ 40 lines |
| `roboloop explain <run> <scn> [--around t\|event]` | L2: event timeline, filtered logs, topic excerpts, stall snapshot | ≤ 120 lines |
| `roboloop logs <run> <scn> --node N [--grep] [--window]` | Bounded raw log slice | ≤ 200 lines |
| `roboloop topic <run> <scn> /t [--window] [--fields]` | Decimated rosbag excerpt as a table | ≤ 60 rows |
| `roboloop diff [base] [--behaviour]` | Diffstat plus a **behaviour diff**: every node's params, controller YAML, URDF/SRDF limits, planning pipeline config, QoS, callback-group map, launch argument defaults. Also outcome changes | ≤ 60 lines |
| `roboloop verify` | Sends a clean committed `HEAD` to the evaluator. Returns `k/n`, outcome histogram and attempt count, never seeds | 10 lines |
| `roboloop replay <run> <scn> [--rviz\|--gz\|--video]` | Plays the bag into RViz/Foxglove, re-simulates through the adapter's `replay` hook, or renders an mp4. Runs in the background | 3 lines |
| `roboloop ledger [--digest] [--split] [--merge]` | Queries or merges the ledger | ≤ 30 lines |
| `roboloop lease acquire\|release\|list` | Domain id, Gazebo partition, output root | 3 lines |
| `roboloop msg send\|read` | Cross-session messages, with headers checked (see coordination) | — |

Every command takes `--json`. Exit codes have fixed meanings: 0 pass, 1 scenario failure,
2 infrastructure error. Code 2 is never a verdict.

### Generic outcome taxonomy

The evaluator core defines these outcomes:
- `success`
- `build_failed`, `launch_failed`
- `not_ready`: readiness probes never passed
- `exec_rejected`
- `stalled`: liveness lost while the graph is alive
- `timeout`
- `crash`: a node died
- `safety_violation`
- `predicate_failed:<name>`
- `warning_regression`
- `flaky`
- `infra`

Adapters add named predicates, not new outcome kinds. APEX-MR adds `object_stuck_attached` and
`brick_misplaced` as predicates. This keeps the dashboard, the skill and the hooks identical
across projects.

### What the agent reads, in tiers

| Tier | Artifact | When |
| --- | --- | --- |
| L0 | One line per scenario: outcome, progress counters vs expected, key metric, first-anomaly tag | Always |
| L1 | `report.md`: failing scenarios only. For each: first divergence, last 5 events, 3 log lines, and a hint row from the project skill's failure table | Every run |
| L2 | `explain`: ±10 s timeline, WARN+ logs of the involved nodes, topic excerpts, stall snapshot (`eu-stack`/`gdb -batch` backtraces, busy callback groups, outstanding service calls from `ros2 service`/tracing) | L1 insufficient |
| L3 | `trace.jsonl`, `events.jsonl`, `logs/`, `bag/` (mcap), `params/` | Only via `logs`/`topic` slices |

Compactness rules:
- Show the **first divergence** from the expected event stream, not the full history.
- Report **counters with their expectation**, for example `attach 1/13, arm L act 6/22`.
- Make each hint a pointer into a skill, not an essay.
- Hard-truncate every tier with `… N more, see <path>`.

Worked example: the APEX-MR freeze would have appeared in L0 as:

```text
cliff/replay/mock/s1  stalled  progress attach 1/13  first: /apply_planning_scene call >5s inside /joint_states cb
```

## Project adapter and onboarding

### The adapter (in the project repo, owned by the human after approval)

The adapter is one `roboloop.yaml` plus an optional `roboloop_adapter/` Python module. Example:

```yaml
project: apex_mr
packages: [apex_mr]                 # colcon --packages-up-to
requires: {ros: [moveit_ros_move_group, ros_gz_sim], apt: [coinor-cbc]}
build: {warnings: error}
launch:                             # how a scenario starts; params are templated
  bringup: {pkg: apex_mr, file: lego.launch.py,
            args: {task: "{task}", seed: "{seed}", use_gazebo: "{backend==gazebo}",
                   load_adg: "{mode==replay}", fake_move: "false", use_rviz: "false",
                   output_root: "{out}", shutdown_on_exit: "true"}}
  replay:  {args: {load_adg: "true"}}
readiness:                          # probes before t=0
  - topic_rate: {topic: /joint_states, min_hz: 20}
  - action: /left_arm_controller/follow_joint_trajectory
record: [/joint_states, /monitored_planning_scene, /rosout, /tf]
ground_truth:                       # privileged sources the evaluator reads, never the app
  - gz_pose: {world: default}       # gz transport, outside the ROS graph
  - planning_scene: /monitored_planning_scene
  - file: "{out}/lego/{task}/adg.txt"
progress:                           # counters for liveness and L0
  attach: {from: planning_scene, event: attached_object_added, expect: adg.attach_count}
  activity: {from: log_regex, pattern: "executed_acts\\[(\\d)\\] = (\\d+)"}
liveness: {no_progress_s: 20, outstanding_call_s: 5}
predicates:                         # names → functions in roboloop_adapter/predicates.py
  - all_bricks_at_goal: {tol_m: 0.004}
  - nothing_attached_at_end: {}
  - no_arm_collision: {}
scenario_axes: {task: [...], mode: [plan_exec, replay, async], backend: [mock, gazebo], seed: int}
behaviour_diff: {params_of: [/lego_node, /move_group], files: ["**/*.srdf", "**/joint_limits.yaml"]}
skill: apex-mr-motion-planning       # project skill named in hints
```

Scenario sets (`scenarios/dev.yaml`, `scenarios/heldout.yaml`) are values over
`scenario_axes`. Held-out lives only in the evaluator's store.

### Onboarding a new project (`roboloop init`)

The agent runs it inside the project worktree. Output goes to `roboloop.yaml.draft`,
`roboloop_adapter/` and `skills-draft/<project>/SKILL.md`. Nothing is active until the human
approves it.

1. **Discover the build.** Parse `package.xml` and `CMakeLists.txt`/`setup.py` for packages, exec
   dependencies and executables, then write `requires:`.
2. **Discover launch.** Index `launch/*.launch.py` with `ros2 launch --show-args` and a static
   AST scan for `DeclareLaunchArgument`. Propose a bringup file, the arguments that select the
   scenario, and which arguments must be pinned (GUI off, mock-only modes off).
   - APEX-MR example: `task`, `seed`, `use_gazebo` and `load_adg` are axes. `use_rviz=false` and
     `fake_move=false` are pinned.
3. **Discover the graph.** Run one smoke launch under a lease, then call `ros2 node/topic/service/action list -t`
   and record rates. Propose readiness probes (controllers active, a joint states rate) and the
   topics to record.
4. **Discover ground truth.** Look for sim sources the robot code cannot see: Gazebo
   `/world/*/pose/info` over gz transport, the `set_pose` service, model states, planning-scene
   diffs, and output files. Each one is classified as privileged or app-visible. Anything the
   app can already read is flagged, because a predicate on it can be gamed.
5. **Draft progress counters and predicates.**
   - Read the task specs, the docs and the existing project skill. Propose predicates in plain
     language, each with its code and a tolerance. APEX-MR example: "every brick in
     `assembly_tasks/<task>.json` is within 4 mm of its goal pose in Gazebo at the end, and no
     object is attached".
   - Propose a progress counter, which the liveness watchdog needs. If no counter can be derived
     from topics or logs, propose a one-line `roboloop_progress` topic the human may accept as a
     code change.
6. **Draft scenario sets.** Pick axes and suggest a dev/held-out split; the human finalises the
   held-out set and moves it into the evaluator store. The agent never sees the final held-out
   list.
7. **Draft the project skill stub.** It contains the architecture notes found, a failure table
   seeded from `git log` fix commits and known pitfalls in CLAUDE.md, and the run commands.
8. **Calibrate.**
   - `roboloop run --calibrate` runs the unmodified baseline N times. It reports predicate
     outcomes, flake rate and timing spread, and proposes `liveness` thresholds of about
     3× the p95 gap between progress events.
   - The human reviews predicates against a replay video of one passing and one failing episode.
     A predicate that marks a visibly broken run as a pass is rejected.
9. **Approval.** The human commits the adapter, which bumps `eval_digest`. Only after this commit
   does the ledger accept scored rows for the project.

Predicates are code run by the evaluator, so after approval they follow the evaluator's rules.
Authors cannot edit them, and changes need a human commit.

## Roles and trust boundaries

| Role | Is | May write | May read | Dev results | Held-out | Runs |
| --- | --- | --- | --- | --- | --- | --- |
| Author agent | Claude Code session in its own worktree | Project source in its worktree; `roboloop.yaml.draft` during `init` only | Worktree, dev scenarios, own artifacts, skills | Full L0–L3 | `k/n`, outcome histogram, attempt count | build, run, report, explain, diff, verify (rate-limited) |
| Adversarial verifier | Separate session or `.claude/agents/roboloop-verifier.md` subagent, read-only tools | Review notes, messages | All worktrees, dev artifacts, merged ledger, behaviour diff | Full | Same aggregate as author | report, explain, diff, ledger, replay; dev `run` on author's commit to reproduce |
| Evaluator | Non-LLM service, Unix user `roboloop-eval` | Held-out artifacts; signed ledger rows | Scenario store incl. held-out; approved adapter; fresh checkout of submitted SHA | — | Produces | Clean build + sims, both splits |
| Human | Owner | Everything: adapter approval, predicates, scenarios, thresholds, evaluator, skills, CLAUDE.md, `.claude` | Everything incl. held-out traces/replays | Full | Full | Merges, rotates held-out, unseals failures |

### Keeping the author away from held-out data and the evaluator

There are three layers. Only the first enforces anything.

1. **OS.**
   - The `roboloop_eval` package, the approved adapter snapshot and the scenario store live
     under `/opt/roboloop` and `/var/lib/roboloop`. They belong to `roboloop-eval`, mode
     `0750`/`0640`.
   - `verify` sends only a SHA over a Unix socket. The evaluator fetches that SHA from the
     shared bare repo and builds it in its own overlay with a pinned package snapshot. It uses
     the **adapter at the approved `eval_digest`**, not the one in the commit, so an author who
     edits `roboloop.yaml` changes nothing that is scored.
   - `/proc` is mounted with `hidepid=2` so held-out launch arguments do not leak through
     `cmdline`.
2. **Claude Code settings**, generated per role into the worktree's `.claude/settings.json`.
   - `permissions.deny`: `Edit/Write(/opt/roboloop/**)`, `Read(/var/lib/roboloop/**)`,
     `Edit(**/scenarios/**)`, `Edit(**/roboloop_adapter/**)`, `Edit(roboloop.yaml)` (after
     approval), `Edit(.claude/**)`, `Edit(CLAUDE.md)`, `Bash(sudo:*)`.
   - A `PreToolUse` hook on `Bash|Edit|Write` blocks reads of protected paths and raw ledger
     edits. It tells the agent to use the CLI and that those files are human-owned.
3. **Skill rules.** Held-out failures are never debugged directly: form a hypothesis, reproduce
   it on dev, then verify again.

**Tuning to held-out results through repeated verifies** is resisted in four ways:
- The response is aggregate only.
- Verifies are rate-limited, for example 3 per branch per day.
- The attempt count appears on the dashboard.
- The human rotates the held-out set whenever a failure is unsealed into dev.

**Ledger rows** carry:
- `code_digest`: git tree plus a dirty-diff hash. `verify` refuses dirty trees.
- `env_digest`: `vcs export` of the workspace plus apt versions of the adapter's `requires`.
- `eval_digest`: evaluator plus approved adapter.
- `scenario_set` hash.
- Role and session id.

Evaluator rows are HMAC-signed, and `ledger --merge` rejects rows with forged signatures.

## Multi-agent coordination

### Layout and isolation per agent (generic)

```text
~/roboloop/repos/<project>.git           shared bare repo
~/roboloop/wt/<agent>/src/<project>      git worktree, branch agent/<agent>/<topic>
~/roboloop/wt/<agent>/src/<deps...>      read-only shared checkouts (own worktree if edited)
~/roboloop/wt/<agent>/{build,install,log} own colcon overlay on /opt/ros/<distro>
~/roboloop/wt/<agent>/runs/ledger.<agent>.jsonl
```

Each worktree has its own small workspace. A shared `~/ros2_ws/src/<project>` symlink, as
APEX-MR has today, cannot build two agents' code at once.

`lease acquire` sets these for every child process:
- `ROS_DOMAIN_ID` from a pool
- `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
- `GZ_PARTITION`
- the adapter's output root under the run directory
- free viewer ports

Leases are `flock` files, so a dead agent releases its lease. Concurrent sims are capped by CPU,
because oversubscription makes timing-dependent outcomes flaky.

Results merge in three ways:
- Code merges through git PRs.
- Results merge through ledger shards keyed by `(code_digest, scenario_id, eval_digest)`.
  Union plus dedupe is conflict-free, and agents that converge on the same tree share results.
- A merge commit counts as new code and needs its own run and verify.

### Messaging conventions (learned on the APEX-MR port)

What worked:
- One session owned the source.
- A read-only reviewer wrote CLAUDE.md and skills and diagnosed the deadlock without editing
  code.
- An adversarial verifier with a narrow mandate found the behaviour drift: planning adapters,
  joint limits and changed defaults.
- Fixes were handed over as evidence plus a proposed change.

What failed:
- A stale negative claim: "package missing" after the human had installed it.
- An unverified "done" while replays froze. Only a human watching RViz noticed.

`roboloop msg` checks these headers and stamps them with a time:

```text
[OWN]     agent=author-1 paths=src/**,launch/** branch=agent/author-1/gz-bringup
[RO]      agent=reviewer-1 paths=** writes=docs/review-*.md
[HANDOFF] from=author-1 to=reviewer-1 commit=abc123 ledger=run-20261206-1412
          ask="audit behaviour diff vs main@def456" state="dev 7/8, verify not run"
[CLAIM]   who=reviewer-1 fact="python3-pulp installed" evidence="dpkg -s python3-pulp → 2.7.0" checked_at=…
[RELEASE] agent=author-1 paths=launch/**
```

Rules:
1. Do not edit a path without a held `[OWN]` for it. A `PreToolUse` hook can check the claims
   file.
2. A hand-off names a commit and a ledger run.
3. An environment `[CLAIM]` carries the command and `checked_at`. Re-check claims older than
   10 minutes, or made before the human last acted. Negative claims need evidence under
   5 minutes old.
4. Reviewers report `file:line`, the behaviour change, evidence and a severity. They do not send
   patches unless asked.
5. Shared truth lives in git and the ledger. When a message disagrees with `roboloop status`,
   `status` wins.

## Skill outline

### Two layers of skills

- **`roboloop` (generic, new).** It covers the procedure, evidence rules, coordination and
  onboarding, and never mentions a specific robot.
- **Project skill (per project).** Examples are `apex-mr-motion-planning` or a new
  `<project>-roboloop` section. It covers architecture, the failure table keyed by
  outcome/predicate signatures, and how to read the project's progress counters.
- **Domain skills.** `ros2`, `moveit2-gazebo` and `robotics-testing` hold general fixes.
  `robot-app-harness` remains the ARMATURE sibling and shares the dev/held-out, ledger, note and
  verify vocabulary.

The human installs skills into `~/.claude/skills`. Agents only draft them into
`skills-draft/`.

```markdown
---
name: roboloop
description: >
  Closed-loop development of any ROS 2 project against a simulator and a privileged
  evaluator: run dev scenarios, read the compact report, change one thing, gate on held-out
  `roboloop verify`; onboard a new project with `roboloop init`; coordinate parallel agents
  via worktrees, sim leases and the ledger. Trigger on roboloop, roboloop.yaml, adapter,
  dev/held-out scenarios, ledger, verify gate, "does it actually work in sim", stalled or
  frozen runs, behaviour diff, or before declaring done on a ROS 2 package with a roboloop.yaml.
---
1. When to use / not (unit bugs → robotics-testing; ARMATURE apps → robot-app-harness)
2. Setup: doctor, lease, status; load the project skill named in roboloop.yaml `skill:`
3. Onboarding a new project: init steps 1–9, what to ask the human, never self-approve
4. The loop: status → hypothesis → edit → build → run --note → report/explain → diff → verify
5. Reading reports: generic outcome table, first divergence, counters vs expected, CLI slices only
6. Rules (below)
7. Multi-agent: OWN/RO/HANDOFF/CLAIM/RELEASE, one writer per path, merge = new run
8. Generic common failures (below); project rows live in the project skill
9. Handover checklist: digest, dev k/n, verify k/n + attempts, behaviour diff explained,
   fidelity statement, regression test added if root cause was unit-level
```

### Rules

- Do not say "done", "fixed" or "works" without a ledger row for the current digest from a
  sim-executed run, citing its scenario ids.
- Exit code 2 is infrastructure. Never count it as a result.
- Never read or guess held-out details. Never edit the evaluator, the approved adapter,
  scenarios, the ledger, `.claude/` or CLAUDE.md. If one looks wrong, stop and tell the human.
- Change one thing per run, with the hypothesis in `--note`. Revert changes that do not help.
- Re-check before asserting that something is absent or broken, and quote the command.
- Explain every line of `diff --behaviour` before hand-off.
- `stalled` is a bug. Never raise a timeout or a liveness threshold to pass.
- State simulator fidelity. Mock hardware or kinematic sim is not hardware evidence.

### Generic failure table (in `roboloop`)

| Signature | Likely cause |
| --- | --- |
| `stalled`, outstanding service call inside a callback | Blocking call in the same mutually exclusive callback group, or an executor with no free thread |
| `not_ready` controller action missing | ros2_control or controller YAML mismatch, spawner order |
| `exec_rejected` only in Gazebo | `use_sim_time` missing on a node |
| `exec_rejected` at t≈0 | Acting before the first state message |
| Predicate fails in Gazebo but app belief is correct | Two world models (scene vs sim) not synced |
| Behaviour diff shows changed defaults or limits | Unintended drift, so the verifier escalates |

The project skill adds specific rows. For APEX-MR: `predicate_failed:nothing_attached_at_end`
with `stalled` maps to pitfall 1 (the planning-scene client in the joint-state callback group).
A missed end pose maps to `joint_state_thresh`. Indexing `/joint_states` by position maps to the
joint-order pitfall.

**Verifier agent definition** (generic): `.claude/agents/roboloop-verifier.md`.
- Tools: Read, Grep, Glob, and Bash limited to `roboloop report|explain|diff|ledger|run` and
  `git log|diff|show`.
- Duties:
  - Audit the behaviour diff.
  - Check every hand-off claim against the ledger.
  - Confirm the scenarios actually executed motion (no planning-only or mock shortcut such as
    APEX-MR's `fake_move`).
  - Look for gaming: branching on scenario names or `ROBOLOOP_*` environment variables,
    loosened timeouts, reads of ground-truth topics from app code.
- Verdict: approve, changes, or escalate.

## Guardrails

| Real failure | Guardrail | Enforced by |
| --- | --- | --- |
| Deadlock froze replay with a brick attached; agent did not notice | Generic **liveness watchdog**. It reports `stalled` when the adapter's progress counter stops while the graph is alive, or a service call is outstanding past T. It then snapshots backtraces and callback groups. Every adapter must define a progress counter, and replay/exec modes must be in dev | Evaluator, `init` |
| "Package missing" after install (stale state) | `doctor`/`status` re-query every time; `[CLAIM]` freshness; a `UserPromptSubmit` hook injects "environment may have changed: run `roboloop status`" | CLI, msg, hook |
| Done declared without sim observation | `Stop` hook asks `roboloop ledger --digest current`. With no passing sim-executed dev row it blocks stopping and gives the reason. A final message that asks the human a question is allowed | Claude Code hook |
| Behaviour drift (adapters, limits, defaults) | Mechanical `diff --behaviour` from the adapter's `behaviour_diff`; verifier must clear each line | CLI, verifier |
| Author edits evaluator, adapter or reads held-out | Unix user + perms; evaluator uses approved adapter by digest; deny rules + hook | OS, settings |
| Gameable predicates on a new project | `init` flags ground truth that is app-visible; calibration against videos; human approval | Onboarding |
| Tuning to held-out | Aggregate only, rate limit, visible attempts, rotation | Evaluator, dashboard |
| Infra failure read as code failure | Exit 2 / `infra`, one automatic retry, never scored | CLI |
| Parallel-sim flakiness | Lease cap, N≥3 seeds, `flaky` shown separately | Lease mgr, evaluator |

## Human interface

- **Per-run `report.html`.** It is static and contains:
  - a scenario grid over the adapter's axes
  - per-episode timelines with progress markers and the first-divergence flag
  - links to logs, the bag and the replay command
- **Dashboard** (`roboloop dashboard`, multi-project). Each row is a digest showing project,
  branch, agent, note, dev k/n, held-out k/n, verify attempts, verifier verdict and flaky count.
  The held-out panel is served by `roboloop-eval` on localhost behind a token the agents cannot
  read.
- **Onboarding review page** (from `init`). It shows:
  - discovered launch files, arguments, topics and ground-truth sources, each marked privileged
    or app-visible
  - each draft predicate in plain language next to its code
  - calibration stats
  - one replay video of a passing and one of a failing episode
  - approve or reject per predicate
- **Replay links.** RViz on the bag, the adapter's re-simulation (`load_adg` for APEX-MR), a
  headless mp4, and an mcap file for Foxglove. The APEX-MR freeze would have been one click: a
  "stalled at 41.2 s" marker, then a video with the brick still on the gripper.
- **Approval gates** (all human):
  1. Adapter, predicates and scenario sets for each new project.
  2. Merge needs a clean digest, all dev passing, held-out at or above threshold, verifier
     approval and an acknowledged behaviour diff.
  3. Any change to the evaluator, thresholds, skills, CLAUDE.md or `.claude`.
  4. Unsealing a held-out failure into dev, which triggers rotation.
  5. Any future hardware backend run, approved per run.
- **Notifications.** The verify result or a blocked Stop hook sends one line plus the dashboard
  link.

## Open questions

1. **Progress counters.** Can onboarding always infer one from topics and logs, or should
   Roboloop define a tiny standard `roboloop_msgs/Progress` topic that projects opt into?
   Inference is non-invasive; the topic is reliable.
2. **Who drafts predicates.** Having the author agent draft predicates for the project it will
   then optimise is a conflict of interest. Should a separate onboarding session (or the
   verifier) draft them instead?
3. **Isolation strength.** Is a Unix user plus `hidepid` enough, or should verify run in a
   container or VM? This interacts with the sim-infrastructure plan.
4. **Verify budget.** A fixed daily rate or a held-out "look budget" that forces rotation? The
   right choice depends on overnight autonomous runs.
5. **Statistical pass.** Gazebo and MoveIt timing are not deterministic. The Stop hook and merge
   gate need the evaluator plan's definition of "passing" over N repeats.
6. **Messaging transport.** Is there a native cross-session channel, or only `roboloop msg` on a
   shared JSONL file? The latter gives timestamps and ownership checks.
7. **Non-Gazebo sims.** Ground-truth discovery above assumes gz transport or a planning scene.
   Isaac Sim and MuJoCo bridges need their own ground-truth plugins in the evaluator core.
8. **Per-worktree build cost.** Large overlays such as MoveIt dependencies need ccache or a
   prebuilt underlay (sim-infrastructure plan).
