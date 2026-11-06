"""Detect blossoms in the TIAGo head RGB-D stream, estimate contact poses, track them.

Subscribes (synchronised):
    rgb_topic          sensor_msgs/Image        /head_front_camera/rgb/image_raw (bgr8)
    depth_topic        sensor_msgs/Image        /head_front_camera/depth/image_raw (32FC1, m)
    camera_info_topic  sensor_msgs/CameraInfo   /head_front_camera/depth/camera_info
In Gazebo Classic both images come from one depth sensor, so they are pixel-aligned.

Publishes:
    ~/detections     strawberry_vision_msgs/FlowerDetectionArray   this frame only (id = -1)
    ~/flowers        strawberry_vision_msgs/FlowerDetectionArray   tracked flowers, stable ids
    ~/markers        visualization_msgs/MarkerArray                RViz / VR display
    ~/debug_image    sensor_msgs/Image                             overlay on the colour image
    TF               <target_frame> -> flower_<id>                 one frame per tracked flower
(``~`` is the node name, ``flower_vision`` in the launch file.)
"""

import time
from collections import deque

import cv2
import message_filters
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo, Image, RegionOfInterest
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformBroadcaster, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from strawberry_vision_msgs.msg import FlowerDetection, FlowerDetectionArray

from ..geometry import apply_transform, invert_transform, rotate
from ..pipeline import DEFAULTS, FlowerPipeline, filter_by_height
from ..ros_utils import (declare_nested, flower_pose_matrix, image_to_numpy, intrinsics_from_camera_info,
                         lookup_matrix, matrix_to_pose, matrix_to_transform_stamped,
                         numpy_to_bgr_image, stamp_to_sec, tf_lag_report, vector3)
from ..tracking import FlowerTracker, Observation


def make_detection(position, normal, standoff_distance, header, **fields):
    msg = FlowerDetection()
    msg.header = header
    contact = flower_pose_matrix(position, normal)
    standoff = contact.copy()
    standoff[:3, 3] = position + standoff_distance * normal
    msg.contact_pose = matrix_to_pose(contact)
    msg.standoff_pose = matrix_to_pose(standoff)
    msg.approach_direction = vector3(-normal)
    msg.standoff_distance = float(standoff_distance)
    msg.reachable = FlowerDetection.REACHABLE_UNKNOWN
    for key, value in fields.items():
        setattr(msg, key, value)
    return msg


def flower_markers(flowers, header, namespace="flowers", highlight_id=None, lifetime_s=0.0):
    markers = MarkerArray()
    clear = Marker()
    clear.header = header
    clear.ns = namespace
    clear.action = Marker.DELETEALL
    markers.markers.append(clear)
    for i, f in enumerate(flowers):
        p = f.contact_pose.position
        n = np.array([-f.approach_direction.x, -f.approach_direction.y, -f.approach_direction.z])
        selected = highlight_id is not None and f.id == highlight_id
        color = ColorRGBA(r=1.0, g=0.85, b=0.1, a=1.0) if selected else ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.9)
        sphere = Marker()
        sphere.header = header
        sphere.ns = namespace
        sphere.id = 3 * i + 1  # id 0 is the DELETEALL marker
        sphere.type = Marker.SPHERE
        sphere.pose.position = p
        sphere.pose.orientation.w = 1.0
        d = max(0.02, float(f.diameter))
        sphere.scale.x = sphere.scale.y = sphere.scale.z = d * (1.3 if selected else 1.0)
        sphere.color = color
        arrow = Marker()
        arrow.header = header
        arrow.ns = namespace
        arrow.id = 3 * i + 2
        arrow.type = Marker.ARROW
        arrow.pose.orientation.w = 1.0
        start = np.array([p.x, p.y, p.z])
        end = start + max(0.03, float(f.standoff_distance)) * n
        arrow.points = [Point(x=float(start[0]), y=float(start[1]), z=float(start[2])),
                        Point(x=float(end[0]), y=float(end[1]), z=float(end[2]))]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.004, 0.009, 0.012
        arrow.color = ColorRGBA(r=0.9, g=0.2, b=0.9, a=0.9) if not selected else ColorRGBA(r=1.0, g=0.5, b=0.0, a=1.0)
        text = Marker()
        text.header = header
        text.ns = namespace
        text.id = 3 * i + 3
        text.type = Marker.TEXT_VIEW_FACING
        text.pose.position.x, text.pose.position.y, text.pose.position.z = p.x, p.y, p.z + 0.04
        text.pose.orientation.w = 1.0
        text.scale.z = 0.025
        text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        text.text = f"{f.id}" if f.id >= 0 else ""
        if f.score > 0:
            text.text += f" ({f.score:.2f})"
        for m in (sphere, arrow, text):
            m.lifetime.sec = int(lifetime_s)
            m.lifetime.nanosec = int((lifetime_s % 1) * 1e9)
            markers.markers.append(m)
    return markers


class FlowerPerceptionNode(Node):
    def __init__(self):
        super().__init__("flower_vision")
        p = self.declare_parameter
        self.rgb_topic = p("rgb_topic", "/head_front_camera/rgb/image_raw").value
        self.depth_topic = p("depth_topic", "/head_front_camera/depth/image_raw").value
        self.info_topic = p("camera_info_topic", "/head_front_camera/depth/camera_info").value
        self.target_frame = p("target_frame", "world").value
        self.max_rate = float(p("max_rate_hz", 10.0).value)
        self.sync_slop = float(p("sync_slop_s", 0.05).value)
        self.tf_timeout = float(p("tf_timeout_s", 0.2).value)
        self.publish_tf = bool(p("publish_tf", True).value)
        self.tf_prefix = p("tf_prefix", "flower_").value
        self.publish_debug = bool(p("publish_debug_image", True).value)
        self.image_reliable = bool(p("image_qos_reliable", True).value)
        self.allow_latest_tf = bool(p("allow_latest_tf", False).value)
        tracker_cfg = declare_nested(self, "tracker.", {
            "match_distance": 0.04, "smoothing": 0.3, "min_hits": 3, "max_misses": 8,
            "persist_out_of_view": True})
        self.pipeline_cfg = declare_nested(self, "", {k: v for k, v in DEFAULTS.items()})
        self.pipeline = FlowerPipeline(self.pipeline_cfg)
        self.standoff_distance = float(self.pipeline_cfg["standoff_distance"])
        self.near = float(self.pipeline_cfg["near"])
        self.far = float(self.pipeline_cfg["far"])
        self.persist = bool(tracker_cfg.pop("persist_out_of_view"))
        self.height_frame = p("height_frame", "world").value   # frame whose z axis points up
        self.tracker = FlowerTracker(**tracker_cfg)

        self.tf_buffer = Buffer()
        # Own thread, so TF keeps arriving while an image is being processed.
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.pub_detections = self.create_publisher(FlowerDetectionArray, "~/detections", 10)
        self.pub_flowers = self.create_publisher(FlowerDetectionArray, "~/flowers", 10)
        self.pub_markers = self.create_publisher(MarkerArray, "~/markers", 10)
        self.pub_debug = self.create_publisher(Image, "~/debug_image", 2)

        # PAL's Gazebo camera publishes RELIABLE; the team's checker found BEST_EFFORT
        # subscriptions starved on their Cyclone DDS setup.
        qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE if self.image_reliable
                         else ReliabilityPolicy.BEST_EFFORT)
        subs = [message_filters.Subscriber(self, Image, self.rgb_topic, qos_profile=qos),
                message_filters.Subscriber(self, Image, self.depth_topic, qos_profile=qos),
                message_filters.Subscriber(self, CameraInfo, self.info_topic, qos_profile=qos)]
        self.sync = message_filters.ApproximateTimeSynchronizer(subs, queue_size=10, slop=self.sync_slop)
        self.sync.registerCallback(self.on_images)
        # Short buffer of synchronised frames; a timer processes the newest one whose TF
        # is available. Bounded, so it never builds a backlog.
        self.frames = deque(maxlen=30)
        period = 1.0 / self.max_rate if self.max_rate > 0 else 0.02
        self.create_timer(period, self.process_latest)

        self.frame_count = 0
        self.tf_failures = 0
        self.processing_times = []
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f"Flower perception: detector={self.pipeline_cfg['detector']}, target_frame={self.target_frame}, "
            f"rgb={self.rgb_topic}, depth={self.depth_topic}")

    # ------------------------------------------------------------------ main callback
    def on_images(self, rgb_msg, depth_msg, info_msg):
        self.frames.append((rgb_msg, depth_msg, info_msg, time.monotonic()))

    def process_latest(self):
        """Process the newest buffered frame whose image-time TF has arrived.

        When TF lags behind the images (slow simulation), frames wait in a short buffer
        for up to tf_timeout_s instead of being dropped at once. The executor is never
        blocked while waiting.
        """
        if not self.frames:
            return
        chosen = None
        for index in range(len(self.frames) - 1, -1, -1):
            rgb_msg, depth_msg, info_msg, _ = self.frames[index]
            frame = depth_msg.header.frame_id or info_msg.header.frame_id
            if self.tf_buffer.can_transform(self.target_frame, frame,
                                            rclpy.time.Time.from_msg(depth_msg.header.stamp)):
                chosen = index
                break
        if chosen is None:
            now = time.monotonic()
            expired = [f for f in self.frames if now - f[3] > self.tf_timeout]
            if expired:
                self.tf_failures += len(expired)
                newest = expired[-1]
                frame = newest[1].header.frame_id or newest[2].header.frame_id
                self.get_logger().warn(
                    f"No TF {self.target_frame} <- {frame} at image time: "
                    f"{tf_lag_report(self.tf_buffer, self.target_frame, frame, newest[1].header.stamp)}",
                    throttle_duration_sec=5.0)
                for _ in expired:
                    self.frames.popleft()
            if not self.allow_latest_tf or not self.frames:
                return
            chosen = len(self.frames) - 1
        rgb_msg, depth_msg, info_msg, _ = self.frames[chosen]
        for _ in range(chosen + 1):   # drop this frame and everything older
            self.frames.popleft()
        camera_frame = depth_msg.header.frame_id or info_msg.header.frame_id
        stamp = rclpy.time.Time.from_msg(depth_msg.header.stamp)
        start = time.perf_counter()
        try:
            bgr, _ = image_to_numpy(rgb_msg)
            depth, kind = image_to_numpy(depth_msg)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return
        if kind != "depth":
            self.get_logger().error(f"{self.depth_topic} is not a depth image", throttle_duration_sec=5.0)
            return
        if bgr.shape[:2] != depth.shape:
            self.get_logger().error(
                f"RGB {bgr.shape[:2]} and depth {depth.shape} differ; register depth to colour first",
                throttle_duration_sec=5.0)
            return
        intr = intrinsics_from_camera_info(info_msg)
        cam_to_target, used_latest = lookup_matrix(self.tf_buffer, self.target_frame, camera_frame,
                                                   stamp, 0.0, fallback_latest=self.allow_latest_tf)
        if cam_to_target is None:
            self.get_logger().warn(f"No TF {self.target_frame} <- {camera_frame} at image time",
                                   throttle_duration_sec=5.0)
            return
        if used_latest:
            self.get_logger().warn("Using latest TF instead of image-time TF", throttle_duration_sec=10.0)

        estimates = self.pipeline.process(bgr, depth, intr)
        cam_to_up = cam_to_target if self.height_frame == self.target_frame else lookup_matrix(
            self.tf_buffer, self.height_frame, camera_frame, stamp, 0.0, fallback_latest=False)[0]
        if cam_to_up is not None:
            h = self.pipeline_cfg["height"]
            estimates = filter_by_height(estimates, cam_to_up, h["min_m"], h["max_m"])

        header = depth_msg.header
        header_out = type(header)()
        header_out.stamp = header.stamp
        header_out.frame_id = self.target_frame
        stamp_s = stamp_to_sec(header.stamp)

        raw = FlowerDetectionArray()
        raw.header = header_out
        raw.camera_frame = camera_frame
        observations = []
        for est in estimates:
            pos = apply_transform(cam_to_target, est.pose.center)[0]
            normal = rotate(cam_to_target, est.pose.normal)[0]
            x0, y0, x1, y1 = est.detection.bbox
            roi = RegionOfInterest(x_offset=int(x0), y_offset=int(y0),
                                   width=int(x1 - x0), height=int(y1 - y0))
            fields = dict(id=-1, stage=est.detection.label, confidence=float(est.detection.score),
                          pose_quality=float(est.pose.quality), diameter=float(est.pose.diameter),
                          distance_to_camera=float(np.linalg.norm(est.pose.center)),
                          num_points=int(est.pose.num_points), blocking_points=int(est.blocking_points),
                          roi=roi, hits=1, last_seen=stamp_s)
            raw.flowers.append(make_detection(pos, normal, self.standoff_distance, header_out, **fields))
            observations.append(Observation(position=pos, normal=normal, diameter=est.pose.diameter,
                                            confidence=est.detection.score, quality=est.pose.quality,
                                            label=est.detection.label, extra=fields))
        self.pub_detections.publish(raw)

        target_to_cam = invert_transform(cam_to_target)

        def expected_visible(position):
            if not self.persist:
                return True
            pc = apply_transform(target_to_cam, position)[0]
            if not (self.near < pc[2] < self.far):
                return False
            u = intr.fx * pc[0] / pc[2] + intr.cx
            v = intr.fy * pc[1] / pc[2] + intr.cy
            margin = 8
            if not (margin <= u < intr.width - margin and margin <= v < intr.height - margin):
                return False
            d = depth[int(v), int(u)]
            # Occluded if something is clearly in front of the flower.
            return bool(np.isfinite(d) and d > pc[2] - 0.03)

        self.tracker.update(observations, stamp_s, expected_visible=expected_visible)
        tracked = FlowerDetectionArray()
        tracked.header = header_out
        tracked.camera_frame = camera_frame
        transforms = []
        for track in sorted(self.tracker.confirmed(), key=lambda t: t.id):
            fields = dict(track.last_observation.extra)
            pc = apply_transform(target_to_cam, track.position)[0]
            fields.update(id=int(track.id), stage=track.label, confidence=float(track.confidence),
                          pose_quality=float(track.quality), diameter=float(track.diameter),
                          distance_to_camera=float(np.linalg.norm(pc)), hits=int(track.hits),
                          last_seen=float(track.last_stamp))
            msg = make_detection(track.position, track.normal, self.standoff_distance, header_out, **fields)
            tracked.flowers.append(msg)
            if self.publish_tf:
                transforms.append(matrix_to_transform_stamped(
                    flower_pose_matrix(track.position, track.normal), self.target_frame,
                    f"{self.tf_prefix}{track.id}", header.stamp))
        self.pub_flowers.publish(tracked)
        if transforms:
            self.tf_broadcaster.sendTransform(transforms)
        self.pub_markers.publish(flower_markers(tracked.flowers, header_out))
        if self.publish_debug and self.pub_debug.get_subscription_count() > 0:
            self.pub_debug.publish(numpy_to_bgr_image(self.draw_debug(bgr, estimates, intr, tracked, target_to_cam),
                                                      rgb_msg.header))
        self.frame_count += 1
        self.processing_times.append(time.perf_counter() - start)

    def draw_debug(self, bgr, estimates, intr, tracked, target_to_cam):
        out = bgr.copy()
        for est in estimates:
            x0, y0, x1, y1 = est.detection.bbox
            cv2.rectangle(out, (x0, y0), (x1, y1), (0, 0, 255), 1)
            c = est.pose.center
            tip = c + 0.05 * est.pose.normal
            if tip[2] > 0.05:
                p0 = (int(intr.fx * c[0] / c[2] + intr.cx), int(intr.fy * c[1] / c[2] + intr.cy))
                p1 = (int(intr.fx * tip[0] / tip[2] + intr.cx), int(intr.fy * tip[1] / tip[2] + intr.cy))
                cv2.arrowedLine(out, p0, p1, (255, 0, 255), 1, tipLength=0.3)
        for f in tracked.flowers:
            p = f.contact_pose.position
            pc = apply_transform(target_to_cam, [p.x, p.y, p.z])[0]
            if pc[2] <= 0.05:
                continue
            u = int(intr.fx * pc[0] / pc[2] + intr.cx)
            v = int(intr.fy * pc[1] / pc[2] + intr.cy)
            if 0 <= u < intr.width and 0 <= v < intr.height:
                cv2.putText(out, str(f.id), (u + 6, v - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (0, 255, 255), 1, cv2.LINE_AA)
        return out

    def report(self):
        if not self.processing_times:
            if self.tf_failures:
                self.get_logger().info(f"Frames arrive but {self.tf_failures} were dropped for missing TF")
            else:
                self.get_logger().info("No synchronised RGB-D frames yet (check topics, QoS and use_sim_time)")
            self.tf_failures = 0
            return
        t = np.array(self.processing_times) * 1000
        self.get_logger().info(
            f"{self.frame_count} frames processed, {len(self.tracker.confirmed())} tracked flowers, "
            f"processing {t.mean():.0f} ms mean / {np.percentile(t, 95):.0f} ms p95, "
            f"{self.tf_failures} dropped for missing TF")
        self.processing_times.clear()
        self.tf_failures = 0


def main(args=None):
    rclpy.init(args=args)
    node = FlowerPerceptionNode()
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
