#!/usr/bin/env bash
# App launcher (adapter-owned): source the frozen world overlay + this checkout's app install, wait until
# both controllers are active, then exec the app so its exit code is this process's exit code.
#   run_app.sh <app_install_prefix> <ready_timeout_s> <ros2 run args...>
# (no set -u: ROS setup scripts reference unset vars)
INSTALL=$1; READY_TIMEOUT=$2; shift 2
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/jazzy/setup.bash
source "${ROBOLOOP_WORLD_WS:-$HOME/roboloop_ws}/install/setup.bash"
if [ ! -f "$INSTALL/setup.bash" ]; then
  echo "run_app.sh: no app install at $INSTALL (build it first)" >&2; exit 3
fi
source "$INSTALL/setup.bash"
python3 "$HERE/wait_ready.py" --timeout "$READY_TIMEOUT" || { echo "run_app.sh: controllers never became active" >&2; exit 3; }
# Grace period so Roboloop's own ready probe (same condition) fires before the app can act; an app that
# fails fast must not end the episode before it is ready (that would read as not_ready).
sleep "${ROBOLOOP_APP_GRACE_S:-4}"
exec ros2 run mujoco_pick_app pick "$@"
