"""Launch TIAGo in the strawberry greenhouse using Gazebo Classic 11."""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import AndSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def shutdown_when_gazebo_exits(event, _context):
    """Keep a closed or crashed Gazebo window from leaving an occupied server."""
    if event.cmd and os.path.basename(event.cmd[0]) in ("gzclient", "gzserver"):
        return [EmitEvent(event=Shutdown(
            reason=f"{event.process_name} exited with code {event.returncode}"
        ))]
    return []


def generate_launch_description():
    world = PathJoinSubstitution(
        [get_package_share_directory("strawberry_greenhouse_sim"), "worlds", "strawberry_greenhouse.world"]
    )
    standard_tiago_launch = PathJoinSubstitution(
        [get_package_share_directory("tiago_gazebo"), "launch", "tiago_gazebo.launch.py"]
    )
    positioned_tiago_launch = PathJoinSubstitution(
        [get_package_share_directory("strawberry_greenhouse_sim"), "launch", "tiago_gazebo_near_flower.launch.py"]
    )
    common_arguments = {
        "world_name": world,
        "gazebo_version": "classic",
        "arm_type": "tiago-arm",
        "camera_model": "orbbec-astra",
        "is_public_sim": "True",
        "moveit": LaunchConfiguration("moveit"),
        "navigation": "False",
        "gzclient": LaunchConfiguration("gzclient"),
    }
    return LaunchDescription(
        [
            RegisterEventHandler(OnProcessExit(on_exit=shutdown_when_gazebo_exits)),
            SetEnvironmentVariable(
                "GAZEBO_PLUGIN_PATH",
                os.pathsep.join(filter(None, [
                    os.path.join(get_package_prefix("strawberry_greenhouse_sim"), "lib"),
                    os.environ.get("GAZEBO_PLUGIN_PATH", ""),
                ])),
            ),
            SetEnvironmentVariable(
                "GAZEBO_MODEL_PATH",
                os.pathsep.join(filter(None, [
                    os.path.join(get_package_share_directory("strawberry_greenhouse_sim"), "models"),
                    os.environ.get("GAZEBO_MODEL_PATH", ""),
                ])),
            ),
            DeclareLaunchArgument("gzclient", default_value="True"),
            DeclareLaunchArgument("moveit", default_value="True"),
            DeclareLaunchArgument("near_flower_start", default_value="True"),
            DeclareLaunchArgument("start_x", default_value="0.1"),
            DeclareLaunchArgument("start_y", default_value="0.5"),
            DeclareLaunchArgument("start_yaw", default_value="1.5707963268"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(positioned_tiago_launch),
                launch_arguments={
                    **common_arguments,
                    "start_x": LaunchConfiguration("start_x"),
                    "start_y": LaunchConfiguration("start_y"),
                    "start_yaw": LaunchConfiguration("start_yaw"),
                }.items(),
                condition=IfCondition(LaunchConfiguration("near_flower_start")),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(standard_tiago_launch),
                launch_arguments=common_arguments.items(),
                condition=UnlessCondition(LaunchConfiguration("near_flower_start")),
            ),
            Node(package="strawberry_greenhouse_sim", executable="point_head.py",
                 output="screen", condition=IfCondition(LaunchConfiguration("near_flower_start"))),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=[
                    "--x", LaunchConfiguration("start_x"),
                    "--y", LaunchConfiguration("start_y"),
                    "--z", "0",
                    "--yaw", LaunchConfiguration("start_yaw"),
                    "--frame-id", "world",
                    "--child-frame-id", "odom",
                ],
                condition=IfCondition(LaunchConfiguration("near_flower_start")),
            ),
            Node(
                package="strawberry_greenhouse_sim",
                executable="register_beds.py",
                output="screen",
                arguments=[
                    LaunchConfiguration("start_x"),
                    LaunchConfiguration("start_y"),
                    LaunchConfiguration("start_yaw"),
                ],
                condition=IfCondition(AndSubstitution(
                    LaunchConfiguration("near_flower_start"),
                    LaunchConfiguration("moveit"),
                )),
            ),
        ]
    )
