"""Record synchronised RGB-D frames with camera poses and automatic YOLO labels.

Saves a frame whenever the camera has moved or turned enough since the last saved
frame (drive the base, move the head with ``head_sweep``, or move the torso). The
output folder uses the dataset format of ``labeling.py`` and can be passed straight
to ``evaluate_dataset`` and ``train_yolo``.

Labels come from projecting the mesh-derived ground truth into the image, so they
are only as good as the ``world -> camera`` transform. Check ``previews/`` by eye.
"""

from datetime import datetime
from pathlib import Path

import message_filters
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from ..geometry import invert_transform
from ..ground_truth import read_csv
from ..labeling import auto_label, save_frame, write_dataset_yaml
from ..ros_utils import TfWaitQueue, image_to_numpy, intrinsics_from_camera_info, stamp_to_sec, tf_lag_report


class DatasetRecorderNode(Node):
    def __init__(self):
        super().__init__("flower_dataset_recorder")
        p = self.declare_parameter
        rgb_topic = p("rgb_topic", "/head_front_camera/rgb/image_raw").value
        depth_topic = p("depth_topic", "/head_front_camera/depth/image_raw").value
        info_topic = p("camera_info_topic", "/head_front_camera/depth/camera_info").value
        self.world_frame = p("world_frame", "world").value
        gt_path = p("ground_truth_csv", "").value
        if not gt_path:
            from ament_index_python.packages import get_package_share_directory
            gt_path = str(Path(get_package_share_directory("strawberry_flower_vision")) / "data"
                          / "flower_ground_truth_mesh.csv")
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        out = p("output_dir", "").value or str(Path.home() / "flower_dataset" / stamp)
        self.output_dir = Path(out).expanduser()
        self.min_translation = float(p("min_translation_m", 0.05).value)
        self.min_rotation = np.radians(float(p("min_rotation_deg", 5.0).value))
        self.min_interval = float(p("min_interval_s", 0.5).value)
        self.max_frames = int(p("max_frames", 5000).value)
        self.save_empty = bool(p("save_frames_without_flowers", True).value)
        self.far = float(p("far", 1.6).value)
        self.tf_timeout = float(p("tf_timeout_s", 1.0).value)

        self.flowers = read_csv(gt_path)
        self.last_pose = None
        self.last_stamp = -1e9
        self.count = 0
        self.label_count = 0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        subs = [message_filters.Subscriber(self, Image, rgb_topic, qos_profile=qos),
                message_filters.Subscriber(self, Image, depth_topic, qos_profile=qos),
                message_filters.Subscriber(self, CameraInfo, info_topic, qos_profile=qos)]
        self.sync = message_filters.ApproximateTimeSynchronizer(subs, queue_size=10, slop=0.05)
        self.sync.registerCallback(self.on_images)
        self.queue = TfWaitQueue(self.tf_buffer, self.world_frame, self.tf_timeout)
        self.create_timer(0.1, self.save_ready)
        self.create_timer(10.0, lambda: self.get_logger().info(
            f"{self.count} frames, {self.label_count} flower labels saved in {self.output_dir}"))
        self.get_logger().info(f"Recording to {self.output_dir}")

    def moved_enough(self, pose):
        if self.last_pose is None:
            return True
        dt = np.linalg.norm(pose[:3, 3] - self.last_pose[:3, 3])
        rel = self.last_pose[:3, :3].T @ pose[:3, :3]
        angle = np.arccos(np.clip((np.trace(rel) - 1) / 2, -1, 1))
        return dt >= self.min_translation or angle >= self.min_rotation

    def on_images(self, rgb_msg, depth_msg, info_msg):
        if self.count >= self.max_frames:
            return
        if stamp_to_sec(depth_msg.header.stamp) - self.last_stamp < self.min_interval:
            return
        self.queue.add((rgb_msg, depth_msg, info_msg), depth_msg.header.frame_id, depth_msg.header.stamp)

    def save_ready(self):
        ready, expired = self.queue.pop_ready()
        if expired:
            _, source, stamp = expired[-1]
            self.get_logger().warn(f"{len(expired)} frames skipped, no TF at image time: "
                                   f"{tf_lag_report(self.tf_buffer, self.world_frame, source, stamp)}",
                                   throttle_duration_sec=5.0)
        for (rgb_msg, depth_msg, info_msg), cam_to_world in ready:
            if self.count >= self.max_frames:
                return
            t = stamp_to_sec(depth_msg.header.stamp)
            if t - self.last_stamp < self.min_interval or not self.moved_enough(cam_to_world):
                continue
            bgr, _ = image_to_numpy(rgb_msg)
            depth, kind = image_to_numpy(depth_msg)
            if kind != "depth" or bgr.shape[:2] != depth.shape:
                self.get_logger().error("Unexpected image formats", throttle_duration_sec=5.0)
                continue
            intr = intrinsics_from_camera_info(info_msg)
            labels = auto_label(bgr, depth, intr, invert_transform(cam_to_world), self.flowers, far=self.far)
            if not labels and not self.save_empty:
                continue
            save_frame(self.output_dir, f"{self.count:06d}", bgr, depth, intr, cam_to_world, labels, stamp=t,
                       extra={"camera_frame": depth_msg.header.frame_id, "world_frame": self.world_frame,
                              "source": "gazebo"})
            if self.count == 0:
                write_dataset_yaml(self.output_dir)
            self.count += 1
            self.label_count += len(labels)
            self.last_pose = cam_to_world
            self.last_stamp = t

def main(args=None):
    rclpy.init(args=args)
    node = DatasetRecorderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.get_logger().info(f"Saved {node.count} frames to {node.output_dir}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
