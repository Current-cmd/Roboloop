# Roboloop build contract (for every agent working on the MVP)

Source of truth for interfaces: `roboloop/core/adapter_api.py`. Design: `plans/SYNTHESIS.md`.
Plan being executed: MVP week 1 (core + 2 adapters, 4 mutants caught).

## Layout and ownership

| Path | Owner |
|---|---|
| `roboloop/core/` (except `adapter_api.py`), `tests/`, `pyproject.toml`, `LICENSES.md` | Core builder |
| `roboloop/core/adapter_api.py`, this file | Orchestrator (ask before changing; additive changes OK, note them below) |
| `adapters/apex_mr/` | APEX-MR adapter builder |
| `adapters/mujoco_arm/` | MuJoCo adapter builder |
| `~/Developer/APEX-MR` branch `roboloop-hooks` | APEX-MR hooks builder |
| `~/roboloop_ws/`, `~/Developer/mujoco_pick_app/` | MuJoCo infra builder |
| `runs/` | written only by the `roboloop` CLI |
| `sealed/` | held-out scenarios, never read by author agents (empty in MVP) |

Never edit files you don't own. Don't touch `~/ros2_ws/src/Robot_Digital_Twin` or APEX-MR's
uncommitted `docker/` changes. No `sudo`, no apt installs: if something needs root, stop and report it.

## Environment

- Python: `Roboloop/.venv` made with `python3 -m venv --system-site-packages .venv` (so `rclpy`,
  `rosbag2_py` from `/opt/ros/jazzy` work). Always `source /opt/ros/jazzy/setup.bash` first.
- ROS isolation: every agent uses its own `ROS_DOMAIN_ID` range (given in its brief) and
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. The runner leases ids from the range in `ROBOLOOP_DOMAIN_RANGE` (e.g. `40-49`).
- Long commands (builds, sim runs) run in the background or with long timeouts; kill everything
  you start (process groups) before you finish.

## CLI (core builder implements; adapters rely on it)

```
roboloop run    --adapter NAME [--scenario ID] [--repo NAME=PATH] [--note TEXT]   # one episode
roboloop verify --adapter NAME [--n 3]           # every dev scenario x n, k-of-n verdict
roboloop mutate --adapter NAME [--mutant NAME]   # applies each patch in a scratch worktree, runs, expects label
roboloop rescore RUN_DIR                         # re-run checks on a recorded episode (must be deterministic)
roboloop verify --adapter NAME --heldout [--n 3] # held-out scenarios: aggregate counts only (no ids/params)
roboloop ledger [--adapter NAME] [-n 20] [--check]   # --check verifies the row hash chain
roboloop doctor
```
Exit codes: 0 pass, 1 robot/check failure, 2 infrastructure error.

## Run directory

`runs/<YYYYmmdd-HHMMSS>-<adapter>-<scenario>-<k>/` holds `bag/` (MCAP), `episode.json`
(scenario, digest, domain id, timings, proc exit codes, outcome), `report.json`, `report.txt`
(≤ 40 lines), `logs/<proc>.log`. Ledger: `runs/ledger.jsonl`, one row per episode and one per
verify/mutate aggregate: time, kind, adapter, scenario, split, workspace_digest,
evaluator_digest, note, outcome, checks `{name: passed}`.

## Generic checks (core, configured from LaunchSpec / Adapter)

`liveness` (stall watchdog + ended before timeout), `action_results` (no ABORTED goal, and no CANCELED
goal unless a later goal on the same action succeeded (preempt-and-replace), on listed action status
topics, unless the app exited non-zero, i.e. surfaced it), `privileged_procs` (runner-observed: every
privileged proc alive, no member SIGSTOPped, no established member exited, up to teardown),
`protected_drift` (Protected files/keys vs baseline commit), `swallowed_errors` (diff vs baseline
adds `catch(...)`/`except: pass`/ignored return patterns; non-gating warning).

## Change log for adapter_api.py
- v1 (orchestrator): initial.
- v1.1 (core builder, additive): `Mutant.scenario: str | None = None`, the dev scenario a mutant runs on
  (default: first dev scenario; `roboloop mutate --scenario` overrides).
- v1.2 (core fixer, additive; adapter_api.py itself unchanged, all read with getattr, defaults keep old
  behaviour):
  - `Adapter.build_from_export: bool = False`: if True, `build()`/`prepare()` get a clean export of exactly
    the digested files (`.scratch/exports/<state>/<repo name>/`, cached by content) instead of the checkout.
  - `Adapter.generated: list[str] = []`: repo-relative globs excluded from the digest/diffs (generated files).
  - check function attributes `gating = False` / `trusted = False`: used only when the check RAISES, to
    build its failed result (default gating and trusted).
  - convention: `<work_dir>/private/` (if `prepare` creates it) is hidden from non-privileged procs.
- v1.3 (core fixer, additive, read with getattr): `ProcSpec.ro_paths` / `LaunchSpec.ro_paths: list[Path]`:
  extra host paths a sandboxed proc may read although they lie under a masked dir (see isolation below).
  Usually not needed: repos, exports and paths named in the proc's cmd/env are exposed automatically.

## Change log for core behaviour (core fixer, after adversarial review)
- export_repo caches by content AND repo name (`exports/<state>-<name>/<name>`); digest_files raises on a
  missing path (was: an empty digest and a 0-package build).
- Digest covers every file in each repo: tracked + untracked + git-ignored. Excluded only: `.git`, root
  `build/ install/ log/`, `__pycache__`, `*.pyc`, `Adapter.generated`. Content, mode and symlink targets
  are hashed (all code digests changed once). Recorded diffs cover the same file set.
- Workspace digest also hashes the contents of files named in proc cmds (wrapper scripts, params files,
  also inside `bash -c` strings and `NAME:=PATH`) outside the repos, adapter dirs and run dir:
  `episode.json` `proc_files`.
- Evaluator digest is pinned per process (core files at import, adapter files at load); if the tree on
  disk changes mid-command, episode.json gets `evaluator_warning` and ledger rows a `warning` field.
  `rescore` rows carry the rescoring digest plus `original_evaluator_digest`.
- A raising check is a failed result named after it (evidence `check_error: ...`), not infra_error.
  infra_error is runner/host only (including an unreadable bag).
- Build stamps: a successful (or no-op) build writes `.scratch/build_stamps/<key>.json` (key: adapter +
  repo paths) with the code digest; `--no-build` is infra_error unless the stamp matches. Ledger and
  episode.json field `built`: true (built now) / false (nothing to build, or failed) / "stamped".
- Held-out: `run` refuses them (exit 2). `verify --heldout` prints and ledgers aggregates only, no
  per-episode ledger rows. Held-out run dirs are `<stamp>-<adapter>-heldout-<k>`, mode 0700; episode.json
  and reports replace scenario id/params/seed with a hash and drop launch cmd lines, evidence and metrics.
  Checks still get the real scenario in memory; `rescore` re-resolves it by hash.
- Ledger rows carry `prev` = sha256 of the previous line (chain starts after the existing 180 rows).
- ReadyProbe.cmd: one probe at a time, backoff 0.2 s doubling to 2 s, env `ROBOLOOP_READY_REMAINING_S`
  (seconds left before ready timeout) so a probe may block internally; output in `logs/ready_probe.log`.
- Round 4:
  - Domain leases are host-wide per user (`$XDG_RUNTIME_DIR/roboloop/leases`, else
    `/tmp/roboloop-leases-<uid>`; `ROBOLOOP_LEASE_DIR` overrides), no longer `<runs>/.leases`: two roboloop
    processes with different runs dirs (e.g. concurrent pytest sessions) shared domains and mixed DDS
    traffic, which flipped verdicts.
  - collect_area merges colliding entries (both the app's and a privileged `ros2 launch` write
    `ros_log/latest`): directories merge, other collisions are kept as `<name>.<n>`. If collecting still
    fails, the episode is infra_error with the area kept (`episode.json` `area`); a verify carries on.
  - No persistent writable filesystem in the sandbox: every mount is remounted read-only ($HOME included);
    `/tmp` and `/var/tmp` are private tmpfs. `/dev/shm` stays the host's (FastDDS discovery with
    `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` fails with a private one, tested), and at teardown every file
    this user created there during the episode that no live process holds is removed (`shm_removed`).
  - `verify` (dev and `--heldout`) runs scenario x k in a random order; the seed (os.urandom) is recorded
    only in the aggregate ledger row (`order_seed`). The first episode in that order builds.
  - Report: when the label is not `check_failed:*` (e.g. `stalled`), a line `also failing (gating): ...`
    names every failing gating check; evidence shows the first line of every failing check before any
    second lines, then a count of what was left out.
- Round 3: only sandboxed procs get the exposed area's `ros_log`/`ros_home`/`tmp`; the recorder, core
  monitor, ready probe and privileged procs get `<area>/core/*`, which the sandbox never sees (the
  recorder's log names the bag path). The recorder writes the bag to `<area>/bag` (moved to `<run>/bag`).
  At teardown every file under the exposed area dirs (minus `work/private`) is scanned for the run dir
  name, scenario id, scenario hash and seed (if >= 4 digits): hits -> `episode.json` `leaks` and an
  isolation warning in the report (redacted for held-out runs).
- All procs get `ROS_LOG_DIR`, `ROS_HOME`, `TMPDIR` in the opaque area (moved afterwards to
  `<run>/logs/ros`, `<run>/ros_home`, `<run>/tmp`; launch's temp params files honour TMPDIR). Nothing is
  written to ~/.ros or /tmp by an episode. Sandboxed procs' logs are written in the area too (their fd
  paths must not name the run) and moved to `<run>/logs/` after teardown.
- Isolation (`roboloop/core/isolate.py`, `episode.json` `isolation`, `roboloop doctor`):
  - every proc runs in a systemd user scope under `roboloop-<token>.slice`; teardown kills the slice via
    cgroup.kill and checks it is empty (`cgroup_empty`), then the env-token sweep runs as before. Without
    `systemd-run --user` this falls back to the old method, with a warning in episode.json.
  - non-privileged procs run in an unprivileged user+PID+mount namespace (`procs[].sandboxed`): they see
    only their own processes (no other cmdlines, can't signal privileged procs), their escapees die with
    them, the Roboloop tree is read-only; host `/tmp` (private tmpfs), the runs dir, `Roboloop/.scratch`,
    `sealed/`, `~/.cache/roboloop`, `~/.ros`, `/sys/fs/cgroup` and `/run/user/<uid>` are empty tmpfs;
    bound back: the area's `work tmp ros_home ros_log` (rw, `<work>/private` hidden) and, read-only, the
    repos/exports of this run, `ro_paths`, and every existing path under a mask that the proc's cmd or env
    names (a ROS `setup.*`/`local_setup.*` script exposes its install dir). Capabilities are dropped. pid 1 of the namespace forwards SIGINT/SIGTERM; exit codes of signalled apps read 128+N.
    Set `ROBOLOOP_ISOLATION=none` to disable both (debugging).
  - `procs[]` gains `t_exit`, `sandboxed`, `liveness {alive, members, stopped[], vanished[], cgroup}`.

## Known gaps (MVP)
- Same uid everywhere. File modes (0700 held-out dirs) don't stop the author agent or any same-uid
  process outside the sandbox from reading held-out bags/logs, editing the ledger (the hash chain shows
  mid-file edits but not a rewritten chain or truncated tail), core or adapters. Separate-uid isolation
  needs root: M3.
- Non-privileged procs share the network namespace (DDS needs it): they can still publish on any topic
  and call any service; adapters' truth/graph checks must cover that.
- `<work_dir>` is visible (read-write) to the app: per-run truth files belong in `<work_dir>/private/`.
- Paths of exposed repos/installs are visible as strings (e.g. a mutant worktree named after the mutant).
- `/dev/shm` is shared with the host (DDS). Files are cleaned at teardown, but an app could still signal
  across episodes by deleting or modifying pre-existing files there.
- Without user namespaces (e.g. AppArmor `kernel.apparmor_restrict_unprivileged_userns` enforcing),
  privileged procs can be signalled; `privileged_procs` then catches SIGSTOP/kill after the fact.

## Core behaviour adapters can rely on (core builder)
- Repo names are the directory names of `Adapter.repos`; `--repo NAME=PATH` and the mutation runner pass
  the override to `build`/`prepare` as `repos[NAME]`. Always build paths from the `repos` argument, never
  from module constants, or mutants will run the real checkout.
- `build(repos)` argv runs with cwd = run dir, log in `logs/build.log`; non-zero exit = outcome
  `check_failed:build` (exit 1). `run`/`verify` build by default (`--no-build` skips); `mutate` always builds.
- `prepare(...)` gets an empty `work_dir` in the episode's opaque area `runs/.areas/<random>/work` (not
  under the run dir, so no path the app sees names the run or scenario); `<run>/work` is a symlink to it
  during the episode and the real dir afterwards (checks read `ep.run_dir / "work"` as before). The work
  dir and repo paths are normalised out of the workspace digest, so put per-run files there.
- The runner adds `progress_topic` and `action_status_topics` to `record_topics`, records with
  `--include-hidden-topics`, and starts the recorder before the procs. Episode time 0 = recorder up,
  before any proc starts. All procs share one process group, env adds `ROS_DOMAIN_ID`,
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROBOLOOP_EPISODE` (sweep token), `ROS_LOG_DIR`, `ROS_HOME`,
  `TMPDIR` (inside the run dir). Non-privileged procs run sandboxed (see change log below).
- Live watchdog: if `progress_topic` (or `progress_field` on it) does not change for `stall_s` after
  ready, the episode ends at once with `stalled` (not `timeout`). With `done_when="timeout"`, reaching
  the timeout is a normal end, not a `timeout` outcome.
- Ready = every `ReadyProbe.topics` topic seen by the monitor AND the recorder has subscribed to each
  recorded ready/progress topic (under load its discovery lags by seconds). Procs all start together, so
  an app that acts immediately can still lose its first seconds: list a topic the app publishes only once
  up (or a sim topic) in `ReadyProbe.topics`, and don't judge what happens before `t_ready`.
- Offline liveness measures gaps on the bag clock only: between changes of the progress signal, and from
  the last change to the last message on the topic (catches a publisher stuck on one value). A quiet tail
  before the app exits by itself is shutdown, not a stall; the live watchdog covers silence while alive.
- `Episode.messages()` yields mcap_ros2 decoded objects (attribute access; sequences are lists; uint8[]
  is bytes). Topics rosbag2 stored with an empty schema (seen for `action_msgs/msg/GoalStatusArray`)
  are decoded from installed `.msg` files, so source the matching workspace before `rescore`.
- `episode.json` keys checks may read: `ready, timed_out, stalled, stall, done_reason, timings
  {t_ready, t_app_exit, t_end}, procs[{name, exit_code, exited_self, privileged}], launch (LaunchSpec as
  dict), domain_id, start_ns, repos, protected, diffs`. A check that raises is a failed result named after
  it (gating unless the function has `gating = False`); it no longer makes the episode `infra_error`.

