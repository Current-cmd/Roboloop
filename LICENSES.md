# Licenses

Roboloop is licensed under the Apache License, Version 2.0.

## Third-party code and prior art

### rah (robotics agent harness), Apache-2.0

Upstream: github.com/arpitg1304/robotics-agent-skills @ 8a39029, snapshot in `reference/rah/`
(see `reference/rah/LICENSE`). Copyright the rah authors.

Ported and adapted (re-written for out-of-process ROS 2 graphs, not copied verbatim):

| Roboloop | From rah | What was taken |
|---|---|---|
| `roboloop/core/runner.py` | `rah/runner.py` `run_episode` | episode lifecycle shape: begin, run under a timeout, collect, report |
| `roboloop/core/ledger.py`, `episode.py` (`ledger_row`) | `rah/runner.py` `run` | append-only JSONL ledger row: time, run, split, digest, note, outcome |
| `roboloop/core/digest.py` | `rah/runner.py` `app_digest` | tying each result to a code digest (extended from `*.py` to whole git workspaces) |
| `roboloop/core/report.py` | `rah/runner.py` `format_summary` | compact one-line-per-item summary followed by the first failure details |
| `roboloop/core/cli.py` | `rah/cli.py` | subcommand layout (`run`, `verify`, `doctor`), notes recorded in the ledger, exit code 2 for infrastructure errors |

Nothing from ARMATURE (GPL; `reference/rah/backends/armature/`) is used, loaded or copied.

### Python dependencies

`pyyaml` (MIT), `numpy` (BSD-3-Clause), `mcap` and `mcap-ros2-support` (MIT), installed from PyPI.
ROS 2 Jazzy packages (`rclpy`, `rosbag2`, `rosidl_runtime_py`) are used from the system install (Apache-2.0).

### APEX-MR test fixtures, MIT

Upstream: github.com/intelligent-control-lab/APEX-MR. Copyright (c) 2025 Intelligent Control Lab, MIT License.
`adapters/apex_mr/fixtures/kit/` (task, LEGO library and calibration files), `fixtures/outputs/` (a saved
`adg.txt` and step files produced by APEX-MR) are copies used as frozen test inputs.

### Robot_Digital_Twin URDF, MIT

Upstream: github.com/intelligent-control-lab/Robot_Digital_Twin, MIT License.
`adapters/apex_mr/fixtures/robot/dual_gp4.urdf` is a generated copy pinned for the kinematic checks.
