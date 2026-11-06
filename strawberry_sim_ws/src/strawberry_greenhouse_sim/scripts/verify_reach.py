#!/usr/bin/env python3
"""Plan, and optionally execute, a guarded approach to the starting flower."""

import argparse
import csv
import sys
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, PlanningSceneComponents
from moveit_msgs.srv import GetMotionPlan, GetPlanningScene, GetPositionIK
from rclpy.action import ActionClient
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformListener


FLOWER = "flower_left_01_1"


def wait_result(node, future, timeout):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result() if future.done() else None


def starting_flower():
    path = Path(get_package_share_directory("strawberry_flower_vision")) / "data/flower_ground_truth_mesh.csv"
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if row["name"] == FLOWER:
                return tuple(float(row[axis]) for axis in ("x", "y", "z")), \
                    tuple(float(row[axis]) for axis in ("nx", "ny", "nz"))
    raise RuntimeError(f"Missing {FLOWER} in {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true", help="Execute the verified approach")
    parser.add_argument("--standoff-m", type=float, default=0.15)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(args=sys.argv)[1:])
    if not 0.01 <= args.standoff_m <= 0.5:
        parser.error("--standoff-m must be between 0.01 and 0.5 metres")
    rclpy.init()
    node = rclpy.create_node("strawberry_verify_reach")
    tf_buffer = Buffer()
    listener = TransformListener(tf_buffer, node)
    try:
        scene = node.create_client(GetPlanningScene, "/get_planning_scene")
        ik = node.create_client(GetPositionIK, "/compute_ik")
        planner = node.create_client(GetMotionPlan, "/plan_kinematic_path")
        for client in (scene, ik, planner):
            if not client.wait_for_service(timeout_sec=15.0):
                node.get_logger().error("MoveIt service did not become ready")
                return 1

        scene_request = GetPlanningScene.Request()
        scene_request.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        response = wait_result(node, scene.call_async(scene_request), 10.0)
        objects = {obj.id for obj in response.scene.world.collision_objects} if response else set()
        if not {"strawberry_left_raised_bed", "strawberry_right_raised_bed"} <= objects:
            node.get_logger().error("Raised bed collision boxes are missing from MoveIt")
            return 1

        contact, normal = starting_flower()
        point = PointStamped()
        point.header.frame_id = "gazebo_world"
        point.point.x, point.point.y, point.point.z = tuple(p + args.standoff_m * n for p, n in zip(contact, normal))
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline and rclpy.ok():
            try:
                transform = tf_buffer.lookup_transform("base_footprint", "gazebo_world", rclpy.time.Time())
                tool = tf_buffer.lookup_transform("base_footprint", "arm_tool_link", rclpy.time.Time())
                break
            except Exception:
                rclpy.spin_once(node, timeout_sec=0.2)
        else:
            node.get_logger().error("World-to-robot transform is unavailable")
            return 1
        flower = do_transform_point(point, transform).point

        request = GetPositionIK.Request()
        target = request.ik_request
        target.group_name = "arm_torso"
        target.ik_link_name = "arm_tool_link"
        target.pose_stamped.header.frame_id = "base_footprint"
        pose = target.pose_stamped.pose
        pose.position.x = flower.x
        pose.position.y = flower.y
        pose.position.z = flower.z
        # Match the position-only Servo approach: preserve the current orientation.
        pose.orientation = tool.transform.rotation
        target.robot_state.is_diff = True
        target.avoid_collisions = True
        target.timeout.sec = 3
        solution = wait_result(node, ik.call_async(request), 8.0)
        if solution is None or solution.error_code.val != 1:
            node.get_logger().error(f"No collision-free IK solution: {solution.error_code.val if solution else 'timeout'}")
            return 1

        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = "arm_torso"
        motion.pipeline_id = "ompl"
        motion.num_planning_attempts = 3
        motion.allowed_planning_time = 8.0
        motion.max_velocity_scaling_factor = 0.15
        motion.max_acceleration_scaling_factor = 0.15
        motion.start_state.is_diff = True
        constraints = Constraints()
        for name, value in zip(solution.solution.joint_state.name,
                               solution.solution.joint_state.position):
            if name == "torso_lift_joint" or (name.startswith("arm_") and name.endswith("_joint")):
                joint = JointConstraint()
                joint.joint_name = name
                joint.position = float(value)
                joint.tolerance_above = 0.02
                joint.tolerance_below = 0.02
                joint.weight = 1.0
                constraints.joint_constraints.append(joint)
        motion.goal_constraints = [constraints]
        response = wait_result(node, planner.call_async(request), 15.0)
        plan = response.motion_plan_response if response else None
        if plan is None or plan.error_code.val != 1 or not plan.trajectory.joint_trajectory.points:
            node.get_logger().error(f"Approach planning failed: {plan.error_code.val if plan else 'timeout'}")
            return 1
        node.get_logger().info(
            f"Planned {len(plan.trajectory.joint_trajectory.points)} points toward {FLOWER}; "
            f"tool target in base frame ({pose.position.x:.3f}, {pose.position.y:.3f}, {pose.position.z:.3f}) m"
        )
        if not args.execute:
            return 0

        action = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")
        if not action.wait_for_server(timeout_sec=15.0):
            node.get_logger().error("MoveIt trajectory action unavailable")
            return 1
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = plan.trajectory
        accepted = wait_result(node, action.send_goal_async(goal), 15.0)
        if accepted is None or not accepted.accepted:
            node.get_logger().error("MoveIt rejected the approach trajectory")
            return 1
        result = wait_result(node, accepted.get_result_async(), 120.0)
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code.val != 1:
            node.get_logger().error(f"Approach execution failed: {result.result.error_code.val if result else 'timeout'}")
            return 1
        node.get_logger().info("Executed the flower approach successfully")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
