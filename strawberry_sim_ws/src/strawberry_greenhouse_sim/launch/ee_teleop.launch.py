"""Start TIAGo arm Servo and the shared clutch/velocity gate after Gazebo is running."""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    package_share = get_package_share_directory("strawberry_greenhouse_sim")
    tiago_share = get_package_share_directory("tiago_moveit_config")
    with open(os.path.join(package_share, "config", "ee_servo.yaml"), encoding="utf-8") as stream:
        servo_parameters = {"moveit_servo": yaml.safe_load(stream)}

    # Use the same SRDF and kinematics as PAL's move_group launch. Its URDF is
    # published by TIAGo bringup on /robot_description.
    moveit_config = (
        MoveItConfigsBuilder("tiago")
        .robot_description_semantic(
            file_path=os.path.join(tiago_share, "config", "srdf", "tiago.srdf.xacro"),
            mappings={"base_type": "pmb2", "arm_type": "tiago-arm",
                      "end_effector": "pal-gripper", "ft_sensor": "schunk-ft"},
        )
        .robot_description_kinematics(file_path="config/kinematics_kdl.yaml")
        .to_moveit_configs()
    )
    return LaunchDescription([
        Node(
            package="moveit_servo", executable="servo_node_main", output="screen",
            parameters=[servo_parameters, moveit_config.robot_description,
                        moveit_config.robot_description_semantic,
                        moveit_config.robot_description_kinematics,
                        {"use_sim_time": True, "robot_description_timeout": 60.0}],
        ),
        Node(
            package="strawberry_greenhouse_sim", executable="ee_command_gate.py",
            output="screen", parameters=[{"use_sim_time": True}],
        ),
    ])
