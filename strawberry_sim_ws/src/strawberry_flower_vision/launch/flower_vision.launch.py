"""Start the flower vision nodes next to the running greenhouse simulation.

    ros2 launch strawberry_flower_vision flower_vision.launch.py
    ros2 launch strawberry_flower_vision flower_vision.launch.py evaluate:=true
    ros2 launch strawberry_flower_vision flower_vision.launch.py record:=true output_dir:=~/flower_dataset/run1
    ros2 launch strawberry_flower_vision flower_vision.launch.py detector:=yolo model_path:=/path/best.pt

With gazebo_localization:=true (default) all poses are published in the drift-free
frame ``gazebo_world`` (Gazebo's own world origin, from the robot's true pose).
With gazebo_localization:=false they are in ``target_frame`` (default ``world``),
which follows wheel odometry and drifts while driving.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def as_bool(text):
    return str(text).strip().lower() in ("1", "true", "yes", "on")


def nodes(context):
    get = lambda name: context.launch_configurations[name]  # noqa: E731
    localize = as_bool(get("gazebo_localization"))
    standoff = float(get("standoff_distance"))
    if not 0.01 <= standoff <= 0.5:
        raise ValueError("standoff_distance must be between 0.01 and 0.5 metres")
    frame = "gazebo_world" if localize else get("target_frame")
    common = [get("config"), {"use_sim_time": as_bool(get("use_sim_time"))}]
    actions = []
    if localize:
        actions.append(Node(package="strawberry_flower_vision", executable="gazebo_localizer",
                            name="gazebo_localizer", output="screen", parameters=common))
    actions.append(Node(package="strawberry_flower_vision", executable="flower_perception", name="flower_vision",
                        output="screen", parameters=common + [{
                            "detector": get("detector"),
                            "yolo.model_path": get("model_path"),
                            "target_frame": frame,
                            "height_frame": frame,
                            "standoff_distance": standoff,
                            "clearance.length": standoff,
                        }]))
    if as_bool(get("selector")):
        actions.append(Node(package="strawberry_flower_vision", executable="target_selector",
                            name="flower_target_selector", output="screen", parameters=common + [{
                                "selection_mode": get("selection_mode"),
                                "check_reachability": as_bool(get("check_reachability")),
                            }]))
    if as_bool(get("evaluate")):
        actions.append(Node(package="strawberry_flower_vision", executable="vision_evaluator",
                            name="flower_vision_evaluator", output="screen", parameters=common + [{
                                "output_dir": get("output_dir"),
                                "ground_truth_frame": frame if localize else "world",
                            }]))
    if as_bool(get("record")):
        actions.append(Node(package="strawberry_flower_vision", executable="dataset_recorder",
                            name="flower_dataset_recorder", output="screen", parameters=common + [{
                                "output_dir": get("output_dir"),
                                "world_frame": frame if localize else "world",
                            }]))
    return actions


def generate_launch_description():
    config = os.path.join(get_package_share_directory("strawberry_flower_vision"), "config", "flower_vision.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("config", default_value=config),
        DeclareLaunchArgument("standoff_distance", default_value="0.15"),
        DeclareLaunchArgument("gazebo_localization", default_value="true",
                              description="Use Gazebo's true robot pose (frame gazebo_world) instead of odometry"),
        DeclareLaunchArgument("detector", default_value="color", description="color | yolo"),
        DeclareLaunchArgument("model_path", default_value="", description="YOLO weights for detector:=yolo"),
        DeclareLaunchArgument("target_frame", default_value="world",
                              description="Output frame when gazebo_localization:=false"),
        DeclareLaunchArgument("selector", default_value="true"),
        DeclareLaunchArgument("selection_mode", default_value="auto", description="auto | manual"),
        DeclareLaunchArgument("check_reachability", default_value="true"),
        DeclareLaunchArgument("evaluate", default_value="false"),
        DeclareLaunchArgument("record", default_value="false"),
        DeclareLaunchArgument("output_dir", default_value="", description="Folder for evaluation or recording"),
        OpaqueFunction(function=nodes),
    ])
