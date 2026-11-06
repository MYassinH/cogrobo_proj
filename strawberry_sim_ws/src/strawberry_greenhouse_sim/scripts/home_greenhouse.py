#!/usr/bin/env python3
"""Home TIAGo directly to the measured greenhouse arm, torso, and head pose."""

import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


# Snapshot from /joint_states at simulation time 350.026 s on 2026-10-22.
ARM_POSITIONS = [
    0.41194679531873923,
    -0.2653454443887515,
    -1.2578448949988914,
    1.5549422465924714,
    -0.3190699316002217,
    0.5531394032114134,
    -0.6199660024764686,
]
# The longer finger-front TCP needs a higher shoulder to align above the blossom.
TORSO_POSITION = 0.25


def verify_home(node, torso_position):
    expected = {f"arm_{number}_joint": position
                for number, position in enumerate(ARM_POSITIONS, 1)}
    expected.update({"torso_lift_joint": torso_position,
                     "head_1_joint": 0.0, "head_2_joint": -0.65})
    actual = {}

    def on_joint_state(message):
        actual.update(zip(message.name, message.position))

    subscription = node.create_subscription(
        JointState, "/joint_states", on_joint_state, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if all(name in actual and abs(actual[name] - position) <
                   (0.01 if name == "torso_lift_joint" else 0.03)
                   for name, position in expected.items()):
                return True
        node.get_logger().error("Measured greenhouse home pose was not reached")
        return False
    finally:
        node.destroy_subscription(subscription)


def move_joints(node, controller, names, positions, seconds):
    client = ActionClient(node, FollowJointTrajectory,
                          f"/{controller}/follow_joint_trajectory")
    deadline = time.monotonic() + 120.0
    while time.monotonic() < deadline and rclpy.ok():
        if client.wait_for_server(timeout_sec=1.0):
            break
    else:
        node.get_logger().error(f"{controller} action server is unavailable")
        return False

    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = names
    point = JointTrajectoryPoint()
    point.positions = positions
    point.time_from_start.sec = seconds
    goal.trajectory.points = [point]

    # The action server can appear before the controller becomes active.
    while time.monotonic() < deadline and rclpy.ok():
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15.0)
        if future.done() and future.result().accepted:
            break
        node.get_logger().warn(f"{controller} is not active yet; retrying home")
        time.sleep(1.0)
    else:
        node.get_logger().error(f"{controller} rejected the home pose")
        return False
    result = future.result().get_result_async()
    rclpy.spin_until_future_complete(node, result, timeout_sec=seconds + 20.0)
    if not result.done() or result.result().status != GoalStatus.STATUS_SUCCEEDED:
        node.get_logger().error(f"{controller} failed to reach the home pose")
        return False
    return True


def main():
    rclpy.init()
    node = rclpy.create_node("strawberry_home_greenhouse")
    torso_position = float(node.declare_parameter('torso_position', TORSO_POSITION).value)
    if not 0.0 <= torso_position <= .35:
        node.get_logger().error('torso_position must be between 0 and 0.35 m')
        node.destroy_node()
        rclpy.shutdown()
        return 1
    try:
        if not move_joints(node, "torso_controller", ["torso_lift_joint"],
                           [torso_position], 3):
            return 1
        names = [f"arm_{number}_joint" for number in range(1, 8)]
        if not move_joints(node, "arm_controller", names, ARM_POSITIONS, 5):
            return 1
        if not move_joints(node, "head_controller", ["head_1_joint", "head_2_joint"],
                           [0.0, -0.65], 3):
            return 1
        if not verify_home(node, torso_position):
            return 1
        node.get_logger().info("Greenhouse home pose reached")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
