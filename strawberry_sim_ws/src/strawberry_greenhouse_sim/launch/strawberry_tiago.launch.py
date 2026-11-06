"""Launch TIAGo in the strawberry greenhouse using Gazebo Classic 11."""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (AndSubstitution, LaunchConfiguration,
                                  NotSubstitution, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def flower_nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def enabled(name):
        return value(name).lower() in ("true", "1", "yes")

    vision = enabled("flower_vision")
    if vision and enabled("flower_demo"):
        raise RuntimeError("flower_vision and flower_demo are mutually exclusive; use flower_vision:=False for demo")
    standoff = float(value("flower_standoff_m"))
    if not 0.01 <= standoff <= 0.5:
        raise RuntimeError("flower_standoff_m must be between 0.01 and 0.5 metres")
    parameters = {"use_sim_time": True, "standoff_m": standoff,
                  "input_mode": "selected" if vision else "camera",
                  "fixed_frame": "gazebo_world" if vision else "odom"}
    actions = [Node(package="strawberry_greenhouse_sim", executable="flower_transform.py",
                    output="screen", parameters=[parameters])]
    if enabled("moveit"):
        actions.append(Node(package="strawberry_greenhouse_sim", executable="flower_motion_controller.py" if vision else "flower_approach_controller.py",
                            output="screen", parameters=[parameters]))
    if vision:
        if enabled("moveit"):
            actions.append(Node(package="strawberry_greenhouse_sim", executable="flower_assisted_controller.py",
                                output="screen", parameters=[{"use_sim_time":True}]))
        launch_file = os.path.join(get_package_share_directory("strawberry_flower_vision"),
                                   "launch", "flower_vision.launch.py")
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file),
                       launch_arguments={"standoff_distance": str(standoff),
                                         "check_reachability": str(enabled("moveit") and enabled("flower_check_reachability")),
                                         "evaluate": value("flower_evaluate"),
                                         "output_dir": value("flower_output_dir")}.items()))
    if enabled("vr_bridge"):
        actions.append(Node(package="strawberry_greenhouse_sim", executable="vr_state_bridge.py",
                            output="screen", parameters=[{"use_sim_time": True}],
                            arguments=["--frame", "gazebo_world" if vision else "world",
                                       "--vision" if vision else "--no-vision"]))
    if vision and enabled("moveit"):
        actions.append(Node(package="strawberry_greenhouse_sim", executable="register_beds.py",
                            output="screen", parameters=[{"use_sim_time": True}],
                            arguments=[value("start_x"), value("start_y"), value("start_yaw"), "--localized"]))
    return actions


def shutdown_when_gazebo_exits(event, _context):
    """Keep a closed or crashed Gazebo window from leaving an occupied server."""
    if event.cmd and os.path.basename(event.cmd[0]) in ("gzclient", "gzserver"):
        return [EmitEvent(event=Shutdown(
            reason=f"{event.process_name} exited with code {event.returncode}"
        ))]
    return []


def start_servo_after_home(event, _context, ee_teleop_launch):
    """Enable Servo only after the greenhouse home motion succeeds."""
    if event.cmd and os.path.basename(event.cmd[0]) == "home_greenhouse.py" and event.returncode == 0:
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ee_teleop_launch),
            condition=IfCondition(LaunchConfiguration("moveit")),
        )]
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
    ee_teleop_launch = PathJoinSubstitution(
        [get_package_share_directory("strawberry_greenhouse_sim"), "launch", "ee_teleop.launch.py"]
    )
    common_arguments = {
        "world_name": world,
        "gazebo_version": "classic",
        "arm_type": "tiago-arm",
        "camera_model": "orbbec-astra",
        "is_public_sim": "True",
        "moveit": LaunchConfiguration("moveit"),
        # The greenhouse home action below owns the startup arm motion.
        "tuck_arm": "False",
        "navigation": "False",
        "gzclient": LaunchConfiguration("gzclient"),
    }
    return LaunchDescription(
        [
            RegisterEventHandler(OnProcessExit(on_exit=shutdown_when_gazebo_exits)),
            RegisterEventHandler(OnProcessExit(
                on_exit=lambda event, context: start_servo_after_home(
                    event, context, ee_teleop_launch))),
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
            DeclareLaunchArgument("vr_bridge", default_value="False"),
            DeclareLaunchArgument("flower_demo", default_value="False"),
            DeclareLaunchArgument("flower_vision", default_value="True"),
            DeclareLaunchArgument("flower_standoff_m", default_value="0.15"),
            DeclareLaunchArgument("flower_check_reachability", default_value="True"),
            DeclareLaunchArgument("flower_evaluate", default_value="False"),
            DeclareLaunchArgument("flower_output_dir", default_value=""),
            DeclareLaunchArgument("moveit", default_value="True"),
            DeclareLaunchArgument("greenhouse_home", default_value="True"),
            DeclareLaunchArgument("home_torso_m", default_value="0.25"),
            DeclareLaunchArgument("near_flower_start", default_value="True"),
            DeclareLaunchArgument("start_x", default_value="0.1"),
            DeclareLaunchArgument("start_y", default_value="0.75"),
            DeclareLaunchArgument("start_yaw", default_value="1.5707963268"),
            OpaqueFunction(function=flower_nodes),
            Node(package="strawberry_greenhouse_sim", executable="demo_flower_pose.py",
                 output="screen", parameters=[{"use_sim_time": True}],
                 condition=IfCondition(AndSubstitution(
                     LaunchConfiguration("flower_demo"), LaunchConfiguration("near_flower_start")))),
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
            Node(
                package="strawberry_greenhouse_sim", executable="home_greenhouse.py",
                output="screen", parameters=[{"use_sim_time": True,
                    "torso_position": ParameterValue(LaunchConfiguration("home_torso_m"), value_type=float)}],
                condition=IfCondition(LaunchConfiguration("greenhouse_home")),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(ee_teleop_launch),
                condition=IfCondition(AndSubstitution(
                    LaunchConfiguration("moveit"),
                    NotSubstitution(LaunchConfiguration("greenhouse_home")),
                )),
            ),
            Node(package="strawberry_greenhouse_sim", executable="point_head.py",
                 output="screen", condition=IfCondition(AndSubstitution(
                     LaunchConfiguration("near_flower_start"),
                     NotSubstitution(LaunchConfiguration("greenhouse_home")),
                 ))),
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
                    AndSubstitution(LaunchConfiguration("near_flower_start"), LaunchConfiguration("moveit")),
                    NotSubstitution(LaunchConfiguration("flower_vision")),
                )),
            ),
        ]
    )
