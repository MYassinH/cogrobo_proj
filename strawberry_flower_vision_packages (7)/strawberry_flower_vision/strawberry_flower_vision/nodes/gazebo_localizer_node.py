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
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.broadcaster = TransformBroadcaster(self)
        self.client = self.create_client(GetEntityState, self.service_name)
        # Poses wait here until odom -> base_footprint at the same time is available.
        self.queue = TfWaitQueue(self.tf_buffer, self.odom_frame, timeout_s=1.0)
        self.pending = False
        self.published = 0
        self.last_drift = None
        self.create_timer(1.0 / rate, self.tick)
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f"Publishing {self.odom_frame} -> {self.output_frame} from Gazebo pose of '{self.entity}' "
            f"via {self.service_name}")

    def tick(self):
        if not self.client.service_is_ready():
            self.get_logger().warn(f"Waiting for {self.service_name} (gazebo_ros_state plugin)",
                                   throttle_duration_sec=10.0)
        elif not self.pending:
            request = GetEntityState.Request()
            request.name = self.entity
            request.reference_frame = self.reference
            self.pending = True
            self.client.call_async(request).add_done_callback(self.on_state)
        self.publish_ready()

    def on_state(self, future):
        self.pending = False
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().warn(f"get_entity_state failed: {error}", throttle_duration_sec=10.0)
            return
        if response is None or not response.success:
            self.get_logger().warn(f"Gazebo has no entity named '{self.entity}'", throttle_duration_sec=10.0)
            return
        true_base = pose_to_matrix(response.state.pose)   # gazebo_world <- base_footprint
        self.queue.add((true_base, response.header.stamp), self.base_frame, response.header.stamp)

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
