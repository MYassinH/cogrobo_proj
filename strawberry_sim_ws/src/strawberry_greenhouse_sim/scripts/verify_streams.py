#!/usr/bin/env python3
"""Confirm the TIAGo simulation publishes usable sensor and state messages."""

import sys
import time
import argparse

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, JointState, LaserScan


TARGETS = {
    "/head_front_camera/rgb/image_raw": Image,
    "/head_front_camera/depth/image_raw": Image,
    "/base_imu": Imu,
    "/scan_raw": LaserScan,
    "/joint_states": JointState,
    "/mobile_base_controller/odom": Odometry,
}


def summary(message):
    if isinstance(message, Image):
        return f"{message.width}x{message.height} {message.encoding}, {len(message.data)} bytes"
    if isinstance(message, JointState):
        return f"{len(message.name)} joints"
    if isinstance(message, LaserScan):
        return f"{len(message.ranges)} ranges from {message.range_min:.2f} to {message.range_max:.2f} m"
    if isinstance(message, Odometry):
        position = message.pose.pose.position
        return f"position ({position.x:.3f}, {position.y:.3f}) m"
    return f"frame {message.header.frame_id}"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=0,
                        help="Monitor streams for this many wall-clock seconds")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(args=sys.argv)[1:])
    if args.duration < 0:
        parser.error("--duration must be nonnegative")
    rclpy.init()
    node = rclpy.create_node("strawberry_sim_stream_check")
    received = {}
    counts = {topic: 0 for topic in TARGETS}
    last_arrival = {}
    longest_gap = {topic: 0.0 for topic in TARGETS}
    clock_span = []
    subscriptions = []

    for topic, message_type in TARGETS.items():
        def callback(message, topic=topic):
            now = time.monotonic()
            counts[topic] += 1
            if topic in last_arrival:
                longest_gap[topic] = max(longest_gap[topic], now - last_arrival[topic])
            last_arrival[topic] = now
            if topic not in received:
                received[topic] = summary(message)

        # PAL's Gazebo camera advertises RELIABLE. On this Cyclone DDS host,
        # BEST_EFFORT image subscriptions only received an initial frame.
        qos = (QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
               if message_type is Image else qos_profile_sensor_data)
        subscriptions.append(node.create_subscription(message_type, topic, callback, qos))
    def clock_callback(message):
        timestamp = message.clock.sec + message.clock.nanosec * 1e-9
        if len(clock_span) < 2:
            clock_span.append(timestamp)
        else:
            clock_span[1] = timestamp

    subscriptions.append(node.create_subscription(
        Clock, "/clock", clock_callback, qos_profile_sensor_data,
    ))

    started = time.monotonic()
    deadline = started + (args.duration if args.duration else 30.0)
    while time.monotonic() < deadline and (args.duration or len(received) < len(TARGETS)):
        rclpy.spin_once(node, timeout_sec=0.5)

    for topic in TARGETS:
        details = received.get(topic, "NO MESSAGE")
        if args.duration:
            elapsed = time.monotonic() - started
            rate = counts[topic] / max(elapsed, 1e-6)
            gap = max(longest_gap[topic],
                      time.monotonic() - last_arrival[topic] if topic in last_arrival else elapsed)
            details += (f", {counts[topic]} messages, {rate:.2f} Hz wall, "
                        f"longest observed gap {gap:.2f} s")
        print(f"{topic}: {details}")
    if args.duration and len(clock_span) == 2:
        print(f"simulation speed: {(clock_span[1] - clock_span[0]) / (time.monotonic() - started):.2f}x real time")

    success = len(received) == len(TARGETS) and (
        not args.duration or all(counts[topic] >= 2 for topic in TARGETS)
    )
    node.destroy_node()
    rclpy.shutdown()
    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
