"""Score live detections against the mesh-derived ground truth.

Subscribes to the per-frame detections plus the depth image and camera info used to
decide which ground-truth flowers were visible in that frame. Every `report_period_s`
it logs and publishes a JSON summary; on shutdown it writes ``summary.json`` and
``detections.csv`` to `output_dir`.

Ground truth is in the Gazebo world frame. The robot's ``world -> odom`` transform
is the static one from the team launch file, so after driving, any wheel-odometry
drift shows up as position error.
"""

import csv
import json
from datetime import datetime
from pathlib import Path

import message_filters
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from strawberry_vision_msgs.msg import FlowerDetectionArray

from ..evaluation import Metrics, visible_ground_truth
from ..geometry import apply_transform, invert_transform, rotate
from ..ground_truth import read_csv
from ..ros_utils import (TfWaitQueue, image_to_numpy, intrinsics_from_camera_info, lookup_matrix,
                         stamp_to_sec, tf_lag_report)


def default_ground_truth():
    from ament_index_python.packages import get_package_share_directory
    return str(Path(get_package_share_directory("strawberry_flower_vision")) / "data" / "flower_ground_truth_mesh.csv")


class VisionEvaluatorNode(Node):
    def __init__(self):
        super().__init__("flower_vision_evaluator")
        p = self.declare_parameter
        self.detections_topic = p("detections_topic", "/flower_vision/detections").value
        self.depth_topic = p("depth_topic", "/head_front_camera/depth/image_raw").value
        self.info_topic = p("camera_info_topic", "/head_front_camera/depth/camera_info").value
        self.gt_frame = p("ground_truth_frame", "world").value
        gt_path = p("ground_truth_csv", "").value or default_ground_truth()
        self.far = float(p("far", 1.6).value)
        self.gate = float(p("match_gate", 0.05).value)
        self.report_period = float(p("report_period_s", 10.0).value)
        # Waiting is fine here: the evaluator is not in the control loop.
        self.tf_timeout = float(p("tf_timeout_s", 1.0).value)
        self.missing_tf = 0
        self.moving_speed = float(p("moving_speed_mps", 0.02).value)
        self.moving_turn = float(p("moving_turn_dps", 3.0).value)
        self.previous_camera = None
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        out = p("output_dir", "").value or str(Path.home() / ".ros" / "flower_vision_eval" / stamp)
        self.output_dir = Path(out).expanduser()

        self.flowers = read_csv(gt_path)
        self.metrics = Metrics(match_gate=self.gate)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.pub_summary = self.create_publisher(String, "/flower_vision/evaluation", 10)

        image_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        subs = [message_filters.Subscriber(self, FlowerDetectionArray, self.detections_topic, qos_profile=10),
                message_filters.Subscriber(self, Image, self.depth_topic, qos_profile=image_qos),
                message_filters.Subscriber(self, CameraInfo, self.info_topic, qos_profile=image_qos)]
        self.sync = message_filters.ApproximateTimeSynchronizer(subs, queue_size=30, slop=0.02)
        self.sync.registerCallback(self.on_frame)
        self.queue = TfWaitQueue(self.tf_buffer, self.gt_frame, self.tf_timeout)
        self.create_timer(0.1, self.evaluate_ready)
        self.create_timer(self.report_period, self.report)
        has_normals = sum(f.normal is not None for f in self.flowers)
        self.get_logger().info(f"Evaluating {self.detections_topic} against {len(self.flowers)} flowers "
                               f"({has_normals} with normals) from {gt_path}; results -> {self.output_dir}")

    def on_frame(self, det_msg, depth_msg, info_msg):
        self.queue.add((det_msg, depth_msg, info_msg), depth_msg.header.frame_id, depth_msg.header.stamp)

    def evaluate_ready(self):
        ready, expired = self.queue.pop_ready()
        if expired:
            self.missing_tf += len(expired)
            _, source, stamp = expired[-1]
            self.get_logger().warn(
                f"Missing TF for evaluation frame ({self.missing_tf} skipped so far): "
                f"{tf_lag_report(self.tf_buffer, self.gt_frame, source, stamp)}", throttle_duration_sec=5.0)
        for (det_msg, depth_msg, info_msg), cam_to_gt in ready:
            self.evaluate(det_msg, depth_msg, info_msg, cam_to_gt)

    def evaluate(self, det_msg, depth_msg, info_msg, cam_to_gt):
        depth, kind = image_to_numpy(depth_msg)
        if kind != "depth":
            return
        intr = intrinsics_from_camera_info(info_msg)
        stamp = rclpy.time.Time.from_msg(depth_msg.header.stamp)
        if det_msg.header.frame_id == self.gt_frame:
            det_to_gt = np.eye(4)
        else:
            det_to_gt, _ = lookup_matrix(self.tf_buffer, self.gt_frame, det_msg.header.frame_id, stamp, 0.0,
                                         fallback_latest=False)
            if det_to_gt is None:
                self.missing_tf += 1
                return
        predictions = []
        for f in det_msg.flowers:
            pos = np.array([f.contact_pose.position.x, f.contact_pose.position.y, f.contact_pose.position.z])
            normal = -np.array([f.approach_direction.x, f.approach_direction.y, f.approach_direction.z])
            predictions.append({
                "position": apply_transform(det_to_gt, pos)[0],
                "normal": rotate(det_to_gt, normal)[0],
                "quality": f.pose_quality, "confidence": f.confidence,
                "num_points": f.num_points, "blocking_points": f.blocking_points,
                "range_m": f.distance_to_camera,
            })
        visible = visible_ground_truth(self.flowers, invert_transform(cam_to_gt), depth, intr, far=self.far)
        context = self.motion_context(cam_to_gt, stamp_to_sec(depth_msg.header.stamp))
        # Latency: from image time to now on the node clock (sim time under Gazebo).
        latency = stamp_to_sec(self.get_clock().now().to_msg()) - stamp_to_sec(depth_msg.header.stamp)
        self.metrics.add_frame(predictions, visible, frame_id=f"{stamp_to_sec(depth_msg.header.stamp):.3f}",
                               latency=max(0.0, latency), all_truth=self.flowers, context=context)

    def motion_context(self, cam_to_gt, t):
        """Camera speed since the previous evaluated frame; 'moving' above the thresholds."""
        context = {"state": "static", "camera_speed_mps": 0.0, "camera_turn_dps": 0.0}
        if self.previous_camera is not None:
            prev, t_prev = self.previous_camera
            dt = t - t_prev
            if dt > 1e-3:
                speed = np.linalg.norm(cam_to_gt[:3, 3] - prev[:3, 3]) / dt
                rel = prev[:3, :3].T @ cam_to_gt[:3, :3]
                turn = np.degrees(np.arccos(np.clip((np.trace(rel) - 1) / 2, -1, 1))) / dt
                context.update(camera_speed_mps=float(speed), camera_turn_dps=float(turn))
                if speed > self.moving_speed or turn > self.moving_turn:
                    context["state"] = "moving"
        self.previous_camera = (cam_to_gt, t)
        return context

    def summary(self):
        s = self.metrics.summary()
        s["latency_note"] = "image stamp to evaluator receipt, simulation clock"
        s["frames_skipped_missing_tf"] = self.missing_tf
        return s

    def report(self):
        if self.metrics.frames == 0:
            self.get_logger().info("No evaluated frames yet")
            return
        s = self.summary()
        self.pub_summary.publish(String(data=json.dumps(s)))
        self.save(quiet=True)  # keep files current in case the node is killed
        self.get_logger().info(
            f"frames {s['frames']}  precision {s['precision']:.3f}  recall {s['recall']:.3f}  "
            f"pos err median {s.get('position_error_mm_median', float('nan')):.1f} mm  "
            f"normal err median {s.get('normal_error_deg_median', float('nan')):.1f} deg")

    def save(self, quiet=False):
        if self.metrics.frames == 0:
            return
        self.output_dir.mkdir(parents=True, exist_ok=True)
        (self.output_dir / "summary.json").write_text(json.dumps(self.summary(), indent=2))
        rows = self.metrics.all_rows()
        if rows:
            keys = sorted({k for row in rows for k in row})
            with (self.output_dir / "detections.csv").open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=keys)
                writer.writeheader()
                writer.writerows(rows)
        if not quiet:
            print(f"[flower_vision_evaluator] results written to {self.output_dir}", flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = VisionEvaluatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
