#!/usr/bin/env python3
"""Add the two raised beds to MoveIt's collision scene."""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from shape_msgs.msg import SolidPrimitive


def bed_object(name, world_y, start_x, start_y, start_yaw):
    # Odom starts at TIAGo's Gazebo placement pose and then stays fixed as it drives.
    dx, dy = 2.5 - start_x, world_y - start_y
    obj = CollisionObject()
    obj.header.frame_id = "odom"
    obj.id = f"strawberry_{name}_raised_bed"
    box = SolidPrimitive()
    box.type = SolidPrimitive.BOX
    box.dimensions = [8.3, 0.85, 0.34]
    obj.primitives.append(box)
    pose = Pose()
    pose.position.x = math.cos(start_yaw) * dx + math.sin(start_yaw) * dy
    pose.position.y = -math.sin(start_yaw) * dx + math.cos(start_yaw) * dy
    pose.position.z = 0.17
    pose.orientation.z = -math.sin(start_yaw / 2.0)
    pose.orientation.w = math.cos(start_yaw / 2.0)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD
    return obj


def main():
    args = rclpy.utilities.remove_ros_args(args=sys.argv)
    if len(args) != 4:
        print("usage: register_beds.py START_X START_Y START_YAW", file=sys.stderr)
        return 2
    start_x, start_y, start_yaw = map(float, args[1:])
    rclpy.init()
    node = rclpy.create_node("strawberry_register_beds")
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    odom_ready = [False]

    def on_odometry(_message):
        odom_ready[0] = True

    subscription = node.create_subscription(
        Odometry, "/mobile_base_controller/odom", on_odometry, qos_profile_sensor_data
    )
    try:
        deadline = time.monotonic() + 90.0
        while time.monotonic() < deadline and rclpy.ok():
            if client.wait_for_service(timeout_sec=1.0):
                break
        else:
            node.get_logger().error("MoveIt planning scene service did not become ready")
            return 1
        while not odom_ready[0] and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)
        if not odom_ready[0]:
            node.get_logger().error("TIAGo odometry did not become ready")
            return 1
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.world.collision_objects = [
            bed_object("left", 1.55, start_x, start_y, start_yaw),
            bed_object("right", -1.55, start_x, start_y, start_yaw),
        ]
        # MoveIt's service can become ready before robot_state_publisher has
        # connected odom to its base_footprint planning frame.
        def apply_scene():
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
            return future.done() and future.result() is not None and future.result().success

        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline and rclpy.ok():
            if apply_scene():
                break
            time.sleep(2.0)
        else:
            node.get_logger().error("MoveIt did not accept raised bed collision boxes")
            return 1
        node.get_logger().info("Registered both raised beds in MoveIt's odom collision scene")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
