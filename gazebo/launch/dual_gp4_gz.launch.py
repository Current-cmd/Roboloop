"""Dual GP4 cell in Gazebo Harmonic with gz_ros2_control + MoveIt 2 (ROS 2 Jazzy port).

Starts: gz sim (world "default"; server only with headless:=true), robot_state_publisher, the robot spawned from /robot_description,
ros_gz_bridge (/clock and the set_pose service), controller spawners, move_group and RViz. When
task:=<name> is given, the LEGO baseplates and bricks of that APEX-MR task are spawned as visual-only
models that lego_node moves via /world/default/set_pose.
"""
import os
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    share = get_package_share_directory("robot_digital_twin")
    moveit_share = get_package_share_directory("dual_gp4_moveit_config")
    sim = {"use_sim_time": True}
    headless = lc("headless").lower() in ("true", "1", "yes")

    mc = (
        MoveItConfigsBuilder("dual_gp4", package_name="dual_gp4_moveit_config")
        .robot_description(mappings={
            "use_mock_hardware": "false",
            "controllers_file": os.path.join(moveit_share, "config", "ros2_controllers.yaml"),
        })
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    actions = [
        # package://robot_digital_twin/... mesh URIs are resolved through GZ_SIM_RESOURCE_PATH
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
                               os.path.dirname(share) + os.pathsep + os.environ.get("GZ_SIM_RESOURCE_PATH", "")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
            # headless: server only (-s), no GUI client; --headless-rendering keeps sensors working without a display
            launch_arguments={"gz_args": f"{'-s --headless-rendering ' if headless else ''}-r -v 2 {lc('world')}",
                              "on_exit_shutdown": "true"}.items(),
        ),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="log",
             parameters=[mc.robot_description, sim]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="gz_bridge", output="screen",
             arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                        "/world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose"]),
    ]

    spawn_robot = Node(package="ros_gz_sim", executable="create", output="screen",
                       arguments=["-topic", "robot_description", "-name", "dual_gp4"])
    actions.append(spawn_robot)

    spawners = [
        Node(package="controller_manager", executable="spawner", output="screen",
             arguments=["joint_state_broadcaster", "left_arm_controller", "right_arm_controller",
                        "--controller-manager-timeout", "60"],
             parameters=[sim]),
    ]
    actions.append(RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=spawners)))

    actions.append(Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                        parameters=[mc.to_dict(), sim, {"publish_robot_description_semantic": True}]))
    if lc("use_rviz").lower() == "true" and not headless:
        actions.append(Node(package="rviz2", executable="rviz2", output="log",
                            arguments=["-d", os.path.join(moveit_share, "config", "moveit.rviz")],
                            parameters=[mc.robot_description, mc.robot_description_semantic,
                                        mc.robot_description_kinematics, mc.planning_pipelines,
                                        mc.joint_limits, sim]))

    # LEGO bricks / baseplates of an APEX-MR task (visual only)
    task = lc("task")
    if task:
        try:
            apex_share = get_package_share_directory("apex_mr")
            sys.path.insert(0, os.path.join(share, "scripts"))
            from lego_models import task_models
            for name, sdf in task_models(apex_share, task):
                actions.append(Node(package="ros_gz_sim", executable="create", output="log",
                                    arguments=["-string", sdf, "-name", name]))
        except (PackageNotFoundError, FileNotFoundError) as e:
            print(f"[dual_gp4_gz.launch.py] no LEGO models spawned: {e}")
    return actions


def generate_launch_description():
    share = get_package_share_directory("robot_digital_twin")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=os.path.join(share, "worlds", "lego_world.sdf")),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="run gz sim server-only (no GUI) and no RViz, e.g. for CI or Roboloop"),
        DeclareLaunchArgument("task", default_value="", description="APEX-MR task whose bricks to spawn"),
        OpaqueFunction(function=launch_setup),
    ])
