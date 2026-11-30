"""Publish a drift-free world frame from Gazebo's true robot pose.

The simulation ties ``world`` to the robot with a static ``world -> odom`` transform
plus wheel odometry (``odom -> base_footprint``). Wheel odometry drifts, badly when
the wheels slip, so ``world`` stops matching the Gazebo world after driving.

This node asks Gazebo for the robot's true pose (``/get_entity_state``, provided by
the ``gazebo_ros_state`` plugin already loaded in the greenhouse world) and
publishes a frame ``gazebo_world`` that coincides with the Gazebo world origin:

    odom -> gazebo_world  =  T(odom <- base_footprint) * inverse(T(gazebo_world <- base_footprint))

It is published as a child of ``odom`` so the existing TF tree (and the team's
``world`` frame) is left untouched: a frame cannot have two parents in TF, and
lookups work along any path in the tree.

Use ``gazebo_world`` as the vision target frame and ground-truth frame
(``gazebo_localization:=true`` in the launch file does this).
"""

import rclpy
from gazebo_msgs.srv import GetEntityState
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from ..geometry import invert_transform
from ..ros_utils import TfWaitQueue, matrix_to_transform_stamped, pose_to_matrix


class GazeboLocalizer(Node):
    def __init__(self):
        super().__init__("gazebo_localizer")
        p = self.declare_parameter
        self.entity = p("entity_name", "tiago").value
        self.service_name = p("service", "/get_entity_state").value
        self.reference = p("gazebo_reference_frame", "world").value
        self.odom_frame = p("odom_frame", "odom").value
        self.base_frame = p("base_frame", "base_footprint").value
        self.output_frame = p("output_frame", "gazebo_world").value
        rate = float(p("rate_hz", 20.0).value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.client = self.create_client(GetEntityState, self.service_name)
        # Poses wait here until odom -> base_footprint at the same time is available.
        self.queue = TfWaitQueue(self.tf_buffer, self.odom_frame, timeout_s=1.0)
        self.request_timeout = float(p("request_timeout_sec", 0.1).value)
        if not 0.01 <= self.request_timeout <= 0.25:
            raise ValueError("Localization request timeout must be 0.01..0.25 simulation seconds")
        self.pending = None
        self.pending_since = 0
        self.last_ground_truth = -1
        self.last_measurement = -1
        self.last_tick = 0
        # The installed TIAGo model already publishes stamped, world-relative
        # base_footprint ground truth at 100 Hz. Prefer its latest sample over
        # round-trip services; retain the service for other model configurations.
        topic = p("ground_truth_topic", "/ground_truth_odom" if self.entity == "tiago" else "").value
        if topic:
            self.ground_truth = self.create_subscription(Odometry, topic, self.on_ground_truth,
                QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                           reliability=ReliabilityPolicy.BEST_EFFORT))
        self.published = 0
        self.last_drift = None
        self.create_timer(1.0 / rate, self.tick)
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f"Publishing {self.odom_frame} -> {self.output_frame} from Gazebo pose of '{self.entity}' "
            f"via {self.service_name}")

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if now < getattr(self, "last_tick", now):
            self.last_ground_truth = self.last_measurement = -1
            self.queue.items.clear()
        self.last_tick = now
        if self.pending is not None and (now < self.pending_since or
                (now-self.pending_since)/1e9 > self.request_timeout):
            expired, self.pending = self.pending, None
            self.client.remove_pending_request(expired)
            expired.cancel()
            self.get_logger().warn("Gazebo localization request expired; requesting a fresh pose",
                                   throttle_duration_sec=10.0)
        streaming = 0 <= now-getattr(self, "last_ground_truth", -1) <= 150_000_000
        if streaming:
            self.publish_ready()
            return
        if not self.client.service_is_ready():
            self.get_logger().warn(f"Waiting for {self.service_name} (gazebo_ros_state plugin)",
                                   throttle_duration_sec=10.0)
        elif not self.pending:
            request = GetEntityState.Request()
            request.name = self.entity
            request.reference_frame = self.reference
            self.pending = self.client.call_async(request)
            self.pending_since = now
            self.pending.add_done_callback(self.on_state)
        self.publish_ready()

    def on_state(self, future):
        # An expired response must neither clear a newer request nor publish an
        # old correction. Preserve the original Gazebo measurement timestamp.
        if future is not self.pending:
            return
        self.pending = None
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().warn(f"get_entity_state failed: {error}", throttle_duration_sec=10.0)
            return
        if response is None or not response.success:
            self.get_logger().warn(f"Gazebo has no entity named '{self.entity}'", throttle_duration_sec=10.0)
            return
        self.enqueue_pose(response.state.pose, response.header.stamp)

    def enqueue_pose(self, pose, stamp):
        measured = stamp.sec*1_000_000_000+stamp.nanosec
        if measured <= getattr(self, "last_measurement", -1) or measured <= 0:
            return
        self.last_measurement = measured
        true_base = pose_to_matrix(pose)
        self.queue.add((true_base, stamp), self.base_frame, stamp)

    def on_ground_truth(self, message):
        if message.header.frame_id != self.reference or message.child_frame_id != self.base_frame:
            return
        stamp = message.header.stamp
        measured = stamp.sec*1_000_000_000+stamp.nanosec
        now = self.get_clock().now().nanoseconds
        if measured <= 0 or not -100_000_000 <= now-measured <= 150_000_000:
            return
        self.last_ground_truth = measured
        self.enqueue_pose(message.pose.pose, stamp)

    def publish_ready(self):
        ready, expired = self.queue.pop_ready()
        if expired:
            self.get_logger().warn(f"No {self.odom_frame} -> {self.base_frame} TF for Gazebo pose time",
                                   throttle_duration_sec=10.0)
        for (true_base, stamp), odom_base in ready:
            odom_to_world = odom_base @ invert_transform(true_base)
            self.broadcaster.sendTransform(matrix_to_transform_stamped(
                odom_to_world, self.odom_frame, self.output_frame, stamp))
            self.last_drift = odom_base, true_base
            self.published += 1

    def report(self):
        if self.last_drift is None:
            self.get_logger().info("No corrected pose published yet")
            return
        odom_base, true_base = self.last_drift
        self.get_logger().info(
            f"{self.published} corrections published; robot true position "
            f"({true_base[0, 3]:.2f}, {true_base[1, 3]:.2f}) m, odometry position "
            f"({odom_base[0, 3]:.2f}, {odom_base[1, 3]:.2f}) m in the odom frame")
        self.published = 0


def main(args=None):
    rclpy.init(args=args)
    node = GazeboLocalizer()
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
