#!/usr/bin/env python3
"""Aim the head camera down at the flower beside TIAGo's starting pose."""

import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint


def main():
    rclpy.init()
    node = rclpy.create_node("strawberry_point_head")
    client = ActionClient(node, FollowJointTrajectory,
                          "/head_controller/follow_joint_trajectory")
    try:
        deadline = time.monotonic() + 90.0
        while time.monotonic() < deadline and rclpy.ok():
            if client.wait_for_server(timeout_sec=1.0):
                break
        else:
            node.get_logger().error("Head controller did not become ready")
            return 1
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["head_1_joint", "head_2_joint"]
        point = JointTrajectoryPoint()
        point.positions = [0.0, -0.65]
        point.time_from_start.sec = 3
        goal.trajectory.points = [point]
        # The action server may appear just before the controller is active.
        # Retry an early rejection instead of leaving the camera at startup pose.
        while time.monotonic() < deadline and rclpy.ok():
            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, future, timeout_sec=15.0)
            if future.done() and future.result().accepted:
                break
            node.get_logger().warn("Head controller not active yet; retrying flower view")
            time.sleep(1.0)
        else:
            node.get_logger().error("Head controller rejected the flower view")
            return 1
        result = future.result().get_result_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=30.0)
        if not result.done() or result.result().status != GoalStatus.STATUS_SUCCEEDED:
            node.get_logger().error("Head camera did not reach the flower view")
            return 1
        node.get_logger().info("Head tilted to -0.65 rad for the nearby flower")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
