"""Publish a recorded or rendered dataset as if it were the TIAGo head camera.

Lets the perception, selector and evaluator nodes run without Gazebo. For every
frame it publishes the colour image, the depth image, camera info, and the TF
``world -> <camera_frame>`` from the frame's stored camera pose, plus a
``world -> base_footprint`` frame below the camera so the selector has a robot frame.

    ros2 run strawberry_flower_vision dataset_replay --ros-args -p dataset:=/path/to/dataset
Run the other nodes with use_sim_time:=false.

With ``odom_drift:=[dx, dy, dyaw]`` it instead publishes a robot-like TF chain
``world -> odom -> base_footprint -> camera`` in which odometry is off by that
offset, and serves ``/get_entity_state`` with the true pose, like Gazebo does. This
reproduces wheel-odometry drift for testing ``gazebo_localizer``.
"""

import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster

from ..labeling import frame_ids, load_frame
from ..ros_utils import matrix_to_transform_stamped, numpy_to_bgr_image


class DatasetReplay(Node):
    def __init__(self):
        super().__init__("flower_dataset_replay")
        p = self.declare_parameter
        self.dataset = p("dataset", "").value
        self.rate = float(p("rate_hz", 10.0).value)
        self.repeat = int(p("repeat_each_frame", 10).value)
        self.loop = bool(p("loop", False).value)
        self.camera_frame = p("camera_frame", "head_front_camera_color_optical_frame").value
        self.world_frame = p("world_frame", "world").value
        # Publish TF this many seconds after the images, to mimic a slow simulation.
        self.tf_delay = float(p("tf_delay_s", 0.0).value)
        self.pending_tf = []
        drift = [float(v) for v in p("odom_drift", [0.0, 0.0, 0.0]).value]
        self.drift = None
        if any(drift):
            c, s_ = np.cos(drift[2]), np.sin(drift[2])
            self.drift = np.array([[c, -s_, 0, drift[0]], [s_, c, 0, drift[1]], [0, 0, 1, 0], [0, 0, 0, 1.0]])
            from gazebo_msgs.srv import GetEntityState
            from tf2_ros import StaticTransformBroadcaster
            self.static_tf = StaticTransformBroadcaster(self)
            self.static_tf.sendTransform(matrix_to_transform_stamped(
                np.eye(4), self.world_frame, "odom", self.get_clock().now().to_msg()))
            self.create_service(GetEntityState, "/get_entity_state", self.on_entity_state)
            self.true_base = np.eye(4)
        if not self.dataset:
            raise SystemExit("Set the 'dataset' parameter")
        self.ids = frame_ids(self.dataset)
        if not self.ids:
            raise SystemExit(f"No frames in {self.dataset}")
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_rgb = self.create_publisher(Image, "/head_front_camera/rgb/image_raw", qos)
        self.pub_depth = self.create_publisher(Image, "/head_front_camera/depth/image_raw", qos)
        self.pub_info = self.create_publisher(CameraInfo, "/head_front_camera/depth/camera_info", qos)
        self.tf = TransformBroadcaster(self)
        self.index = 0
        self.tick = 0
        self.frame = None
        self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info(f"Replaying {len(self.ids)} frames from {self.dataset}")

    def step(self):
        if not rclpy.ok():
            return
        if self.tick % self.repeat == 0:
            if self.index >= len(self.ids):
                if not self.loop:
                    self.get_logger().info("Replay finished", once=True)
                    return
                self.index = 0
            self.frame = load_frame(self.dataset, self.ids[self.index])
            self.index += 1
        self.tick += 1
        bgr, depth, intr, cam_to_world, _ = self.frame
        stamp = self.get_clock().now().to_msg()

        base = np.eye(4)
        base[:2, 3] = cam_to_world[:2, 3]
        forward = cam_to_world[:3, 2].copy()
        yaw = np.arctan2(forward[1], forward[0])
        base[:3, :3] = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        if self.drift is None:
            transforms = [
                matrix_to_transform_stamped(cam_to_world, self.world_frame, self.camera_frame, stamp),
                matrix_to_transform_stamped(base, self.world_frame, "base_footprint", stamp),
            ]
        else:
            self.true_base = base
            transforms = [
                matrix_to_transform_stamped(self.drift @ base, "odom", "base_footprint", stamp),
                matrix_to_transform_stamped(np.linalg.inv(base) @ cam_to_world, "base_footprint",
                                            self.camera_frame, stamp),
            ]
        self.pending_tf.append((time.monotonic() + self.tf_delay, transforms))
        while self.pending_tf and self.pending_tf[0][0] <= time.monotonic():
            self.tf.sendTransform(self.pending_tf.pop(0)[1])

        rgb = numpy_to_bgr_image(bgr, None)
        rgb.header.stamp = stamp
        rgb.header.frame_id = self.camera_frame
        d = Image()
        d.header = rgb.header
        d.height, d.width = depth.shape
        d.encoding = "32FC1"
        d.is_bigendian = 0
        d.step = d.width * 4
        d.data = np.ascontiguousarray(depth, dtype="<f4").tobytes()
        info = CameraInfo()
        info.header = rgb.header
        info.width, info.height = intr.width, intr.height
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        info.k = [intr.fx, 0.0, intr.cx, 0.0, intr.fy, intr.cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [intr.fx, 0.0, intr.cx, 0.0, 0.0, intr.fy, intr.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        try:
            self.pub_rgb.publish(rgb)
            self.pub_depth.publish(d)
            self.pub_info.publish(info)
        except Exception:  # context already shut down (Ctrl-C between timer ticks)
            pass


    def on_entity_state(self, request, response):
        from ..ros_utils import matrix_to_pose
        response.header.stamp = self.get_clock().now().to_msg()
        response.header.frame_id = "world"
        response.state.pose = matrix_to_pose(self.true_base)
        response.success = True
        return response


def main(args=None):
    rclpy.init(args=args)
    node = DatasetReplay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
