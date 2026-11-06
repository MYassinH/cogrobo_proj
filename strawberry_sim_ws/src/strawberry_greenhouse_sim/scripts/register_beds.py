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
from std_msgs.msg import Bool
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from tf2_ros import Buffer, TransformException, TransformListener

from flower_geometry import Transform, compose


def bed_object(name, world_y, start_x, start_y, start_yaw):
    # Odom starts at TIAGo's Gazebo placement pose and then stays fixed as it drives.
    dx, dy = 2.5 - start_x, world_y - start_y
    obj = CollisionObject()
    obj.header.frame_id = "odom"
    obj.pose.orientation.w = 1.0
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


def localized_bed_object(name, world_y, odom_from_world):
    """Re-express the fixed Gazebo bed in MoveIt's odom planning frame."""
    obj = bed_object(name, world_y, 0.0, 0.0, 0.0)
    bed = compose(odom_from_world, Transform((2.5, world_y, 0.17), (0.0, 0.0, 0.0, 1.0)))
    pose = obj.primitive_poses[0]
    pose.position.x, pose.position.y, pose.position.z = bed.translation
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = bed.rotation
    return obj


def main():
    args = rclpy.utilities.remove_ros_args(args=sys.argv)
    localized = "--localized" in args
    args = [arg for arg in args if arg != "--localized"]
    if len(args) != 4:
        print("usage: register_beds.py START_X START_Y START_YAW [--localized]", file=sys.stderr)
        return 2
    start_x, start_y, start_yaw = map(float, args[1:])
    rclpy.init()
    node = rclpy.create_node("strawberry_register_beds")
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    ready = node.create_publisher(Bool, "/strawberry/flower_scene_ready", 10)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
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
        def scene_request():
            request = ApplyPlanningScene.Request()
            request.scene.is_diff = True
            if localized:
                message = buffer.lookup_transform("odom", "gazebo_world", Time())
                stamp = Time.from_msg(message.header.stamp)
                age = (node.get_clock().now().nanoseconds - stamp.nanoseconds) / 1e9
                if stamp.nanoseconds == 0 or not -0.1 <= age <= .5:
                    raise ValueError("Gazebo localization is stale")
                p, q = message.transform.translation, message.transform.rotation
                transform = Transform((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
                request.scene.world.collision_objects = [
                    localized_bed_object("left", 1.55, transform),
                    localized_bed_object("right", -1.55, transform)]
            else:
                request.scene.world.collision_objects = [
                    bed_object("left", 1.55, start_x, start_y, start_yaw),
                    bed_object("right", -1.55, start_x, start_y, start_yaw)]
            return request
        # MoveIt's service can become ready before robot_state_publisher has
        # connected odom to its base_footprint planning frame.
        def apply_scene():
            try:
                request = scene_request()
            except (TransformException, ValueError):
                rclpy.spin_once(node, timeout_sec=0.1)
                return False
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
            return future.done() and future.result() is not None and future.result().success

        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline and rclpy.ok():
            if apply_scene():
                break
            # Keep TF and /clock flowing while waiting for startup services.
            retry_at = time.monotonic() + 2.0
            while time.monotonic() < retry_at and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
        else:
            node.get_logger().error("MoveIt did not accept raised bed collision boxes")
            return 1
        node.get_logger().info("Registered both raised beds in MoveIt's odom collision scene" +
                               ("; following gazebo_world corrections at 2 Hz" if localized else ""))
        if localized:
            ready.publish(Bool(data=True))
            pending = None
            next_update = 0.0
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
                if pending is not None:
                    if not pending.done():
                        continue
                    response = pending.result()
                    if response is None or not response.success:
                        node.get_logger().error("MoveIt rejected the corrected raised-bed positions")
                    ready.publish(Bool(data=response is not None and response.success))
                    pending = None
                if time.monotonic() < next_update:
                    continue
                next_update = time.monotonic() + .5
                try:
                    pending = client.call_async(scene_request())
                except (TransformException, ValueError) as error:
                    ready.publish(Bool(data=False))
                    node.get_logger().warn(f"Cannot update raised beds: {error}", throttle_duration_sec=5.0)
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
