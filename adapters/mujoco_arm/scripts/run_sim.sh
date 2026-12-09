#!/usr/bin/env bash
# World launcher (adapter-owned, privileged): source the frozen world overlay and exec the sim launch.
#   run_sim.sh <launch args...>
source /opt/ros/jazzy/setup.bash
source "${ROBOLOOP_WORLD_WS:-$HOME/roboloop_ws}/install/setup.bash"
export MUJOCO_GL=${MUJOCO_GL:-egl}
exec ros2 launch roboloop_mujoco_sim sim.launch.py "$@"
