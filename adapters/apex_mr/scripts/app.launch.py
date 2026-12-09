"""Wrapper launch description for the APEX-MR app (adapter-owned; run by scripts/run_app.py).

Includes apex_mr's lego.launch.py unchanged (every launch argument is forwarded) and adds an OnProcessExit
handler that launch itself fires when lego_node exits. The handler writes `lego_node <returncode>` to the
file descriptor named by $ROBOLOOP_EXIT_FD (a pipe run_app.py created; launch starts its children with
close_fds, so lego_node does not inherit it) and shuts launch down. run_app.py exits with that code, so the
app's exit status is lego_node's real return code, not something parsed from text the node can print.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource

NODE = "lego_node"


def _is_lego_node(action) -> bool:
    for attr in ("node_executable", "_Node__node_executable"):
        if getattr(action, attr, None) == NODE:
            return True
    return False


def _on_exit(event, _context):
    if not _is_lego_node(event.action):
        return None
    fd = os.environ.get("ROBOLOOP_EXIT_FD")
    if fd:
        try:
            os.write(int(fd), f"{NODE} {int(event.returncode)}\n".encode())
        except (OSError, ValueError):
            pass
    return [EmitEvent(event=Shutdown(reason=f"{NODE} exited with {event.returncode}"))]


def generate_launch_description():
    lego = os.path.join(get_package_share_directory("apex_mr"), "launch", "lego.launch.py")
    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(on_exit=_on_exit)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(lego)),
    ])
