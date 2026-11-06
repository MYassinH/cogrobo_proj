#!/usr/bin/env python3
"""Inspect the live vision/controller/Unity path; optional isolated simulation motion tests."""

import argparse
import json
import math
import os
from pathlib import Path
import socket
import time
import uuid

import rclpy
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped, Twist, TwistStamped
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from tf2_geometry_msgs import do_transform_point
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import Bool, Int8, Int32, String
from std_srvs.srv import SetBool
from strawberry_vision_msgs.msg import FlowerDetection, FlowerDetectionArray
from tf2_ros import Buffer, TransformListener


def xyz(point):
    return [point.x, point.y, point.z]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("run/vision-integration-result.json"))
    parser.add_argument("--drive-test", action="store_true")
    parser.add_argument("--approach-test", action="store_true")
    parser.add_argument("--selection-test", action="store_true")
    parser.add_argument("--converge", action="store_true", help="With --approach-test, wait up to 40 s for the 1 cm tolerance")
    parser.add_argument("--prepare-drive-m", type=float, default=0.0,
                        help="Move up to 15 cm toward the bed before checking reachability")
    args = parser.parse_args()
    if args.converge and not args.approach_test:
        parser.error("--converge requires --approach-test")
    if not 0 <= args.prepare_drive_m <= .15:
        parser.error("--prepare-drive-m must be between 0 and .15")
    if (args.selection_test or args.drive_test or args.approach_test or args.prepare_drive_m) and os.environ.get("ROS_DOMAIN_ID") != "92":
        parser.error("Motion tests require the isolated test simulation, ROS_DOMAIN_ID=92")
    rclpy.init()
    node = rclpy.create_node("strawberry_vision_integration_check",
                            parameter_overrides=[Parameter("use_sim_time", value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    state, counts, commands = {}, {}, []
    def capture(key):
        def receive(message):
            state[key] = message
            counts[key] = counts.get(key, 0) + 1
        return receive
    for kind, topic, key in [
        (FlowerDetectionArray, "/flower_vision/flowers", "flowers"),
        (FlowerDetection, "/flower_vision/selected_target", "selected"),
        (Int32, "/flower_vision/selected_id", "selected_id"),
        (String, "/flower_vision/selection_mode", "selection_mode"),
        (Bool, "/strawberry/servo_ready", "servo"),
        (Bool, "/strawberry/flower_control_enabled", "enabled"),
        (Bool, "/strawberry/flower_scene_ready", "scene_ready"),
        (Int8, "/strawberry/servo_status", "servo_status"),
        (PoseStamped, "/strawberry/flower_pose_ee", "ee_pose"),
        (TwistStamped, "/strawberry/servo_twist", "gated_twist"),
    ]:
        node.create_subscription(kind, topic, capture(key), 10)
    node.create_subscription(TwistStamped, "/strawberry/flower_twist", commands.append, 100)
    base = node.create_publisher(Twist, "/key_vel", 10)
    select = node.create_publisher(Int32, "/flower_vision/select_id", 10)
    enable = node.create_client(SetBool, "/strawberry/enable_flower_control")
    gazebo = node.create_client(GetEntityState, "/get_entity_state")
    planning_scene = node.create_client(GetPlanningScene, "/get_planning_scene")
    result = {"checks": {}, "counts": counts}

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.02)

    def wait(predicate, seconds=20):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def tf(frame):
        return buffer.lookup_transform("gazebo_world", frame, Time())

    def selected_error():
        return math.dist(xyz(state["selected"].standoff_pose.position), xyz(tf("arm_tool_link").transform.translation))

    def call(client, request):
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(request)
        assert wait(future.done, 8)
        return future.result()

    def alignment():
        request = GetEntityState.Request()
        request.name, request.reference_frame = "tiago", "world"
        response = call(gazebo, request)
        assert response.success
        assert wait(lambda: buffer.can_transform("gazebo_world", "base_footprint", Time.from_msg(response.header.stamp)), 3)
        estimated = buffer.lookup_transform("gazebo_world", "base_footprint", Time.from_msg(response.header.stamp))
        return math.dist(xyz(response.state.pose.position), xyz(estimated.transform.translation))

    def bed_alignment():
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        response = call(planning_scene, request)
        errors = []
        for obj in response.scene.world.collision_objects:
            if obj.id not in ("strawberry_left_raised_bed", "strawberry_right_raised_bed"):
                continue
            point = PointStamped()
            point.header.frame_id = obj.header.frame_id
            point.point = obj.primitive_poses[0].position
            object_transform = TransformStamped()
            object_transform.transform.translation.x, object_transform.transform.translation.y, object_transform.transform.translation.z = xyz(obj.pose.position)
            object_transform.transform.rotation = obj.pose.orientation
            point = do_transform_point(point, object_transform)
            transform = buffer.lookup_transform("gazebo_world", obj.header.frame_id, Time())
            world = do_transform_point(point, transform).point
            expected_y = 1.55 if "left" in obj.id else -1.55
            errors.append(math.dist(xyz(world), [2.5, expected_y, .17]))
        assert len(errors) == 2, "Both raised beds must be present in MoveIt"
        return max(errors)

    try:
        assert wait(lambda: "flowers" in state and state.get("servo", Bool()).data, 70), "Vision or Servo did not become ready"
        if args.prepare_drive_m:
            command = Twist()
            command.linear.x = .06
            assert wait(lambda: buffer.can_transform("gazebo_world", "base_footprint", Time()), 5)
            start_position = xyz(tf("base_footprint").transform.translation)
            until = time.monotonic() + 15
            while time.monotonic() < until and math.dist(start_position, xyz(tf("base_footprint").transform.translation)) < args.prepare_drive_m:
                base.publish(command)
                spin(.05)
            for _ in range(5):
                base.publish(Twist())
                spin(.05)
            spin(3)
            result["preparation_drive_m"] = math.dist(start_position, xyz(tf("base_footprint").transform.translation))
            assert result["preparation_drive_m"] >= args.prepare_drive_m * .9, "Preparation drive did not move the base"
        assert wait(lambda: "flowers" in state and "selected" in state and "ee_pose" in state
                    and state.get("selected_id", Int32(data=-1)).data >= 0
                    and state.get("servo", Bool()).data, 20), "No clear reachable target; reposition the robot before approaching"
        spin(2)
        flowers = state["flowers"].flowers
        result["flowers"] = [{"id": f.id, "position": xyz(f.contact_pose.position),
                              "quality": f.pose_quality, "confidence": f.confidence,
                              "blocking_points": f.blocking_points} for f in flowers]
        result["selected_id"] = state["selected"].id
        result["initial_approach_error_m"] = selected_error()
        result["checks"]["disabled_on_start"] = "enabled" in state and not state["enabled"].data and not commands
        result["checks"]["world_frame"] = state["flowers"].header.frame_id == "gazebo_world"
        result["checks"]["ee_diagnostics"] = state["ee_pose"].header.frame_id == "arm_tool_link"
        result["checks"]["shared_15cm_standoff"] = all(abs(f.standoff_distance - .15) < 1e-5 and
                 abs(math.dist(xyz(f.contact_pose.position), xyz(f.standoff_pose.position)) - .15) < 1e-4 for f in flowers)
        result["base_alignment_before_m"] = alignment()
        result["checks"]["base_alignment_before"] = result["base_alignment_before_m"] < .02
        assert wait(lambda: state.get("scene_ready", Bool()).data, 5), "Corrected collision scene is not ready"
        result["bed_alignment_before_m"] = bed_alignment()
        result["checks"]["collision_scene_aligned"] = result["bed_alignment_before_m"] < .005

        # A real Unity selection packet must reach ROS while motion remains disabled.
        packet = {"version": 1, "session": uuid.uuid4().hex, "sequence": 1,
                  "enabled": False, "baseLinear": 0., "baseAngular": 0.,
                  "toolLinear": [0., 0., 0.], "toolAngular": [0., 0., 0.],
                  "selectFlower": True, "flowerId": state["selected"].id}
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as output:
            run_selection_test = args.selection_test or args.drive_test or args.approach_test
            if not run_selection_test:
                packet = None
            else:
                output.sendto(json.dumps(packet).encode(), ("127.0.0.1", 15044))
                result["checks"]["unity_manual_selection"] = wait(lambda: state.get("selection_mode", String()).data == "manual", 8)
                packet.update(sequence=2, flowerId=-1)
                output.sendto(json.dumps(packet).encode(), ("127.0.0.1", 15044))
                result["checks"]["unity_auto_selection"] = wait(lambda: state.get("selection_mode", String()).data == "auto", 8)
        result["checks"]["selection_does_not_move_arm"] = not commands

        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(("127.0.0.1", 15045))
            receiver.settimeout(3)
            packet = json.loads(receiver.recv(65535))
            result["checks"]["unity_live_state"] = packet.get("fixedFrame") == "gazebo_world" and packet.get("vision") and bool(packet.get("flowers"))
            result["unity_frame_count"] = len(packet["frames"])

        if args.drive_test:
            before = {f.id: xyz(f.contact_pose.position) for f in flowers}
            base_before = xyz(tf("base_footprint").transform.translation)
            command = Twist()
            command.linear.x = .06
            until = time.monotonic() + 1.5
            while time.monotonic() < until:
                base.publish(command)
                spin(.05)
            for _ in range(5):
                base.publish(Twist())
                spin(.05)
            spin(3)
            after = {f.id: xyz(f.contact_pose.position) for f in state["flowers"].flowers}
            common = set(before) & set(after)
            result["max_flower_shift_after_drive_m"] = max((math.dist(before[i], after[i]) for i in common), default=999)
            result["checks"]["stable_ids_after_drive"] = bool(common)
            result["checks"]["stable_world_positions_after_drive"] = result["max_flower_shift_after_drive_m"] < .03
            result["base_alignment_after_m"] = alignment()
            result["checks"]["base_alignment_after_drive"] = result["base_alignment_after_m"] < .02
            result["drive_displacement_m"] = math.dist(base_before, xyz(tf("base_footprint").transform.translation))
            result["checks"]["base_actually_moved"] = result["drive_displacement_m"] > .005
            result["bed_alignment_after_m"] = bed_alignment()
            result["checks"]["collision_scene_aligned_after_drive"] = result["bed_alignment_after_m"] < .005

        if args.approach_test:
            error = selected_error()
            assert .015 < error <= .25, f"Approach test requires the tool 1.5–25 cm from the stand-off; got {error:.3f} m"
            select.publish(Int32(data=state["selected"].id))
            spin(1.5)
            commands.clear()
            response = call(enable, SetBool.Request(data=True))
            assert response.success
            result["checks"]["arm_approach_command"] = wait(lambda: bool(commands), 5)
            if args.converge:
                result["checks"]["reaches_standoff_tolerance"] = wait(lambda: selected_error() <= .011, 40)
                result["servo_status_at_goal"] = state.get("servo_status", Int8(data=-1)).data
            else:
                spin(.5)
            response = call(enable, SetBool.Request(data=False))
            assert response.success
            spin(.5)
            count = len(commands)
            stopped_position = xyz(tf("arm_tool_link").transform.translation)
            spin(.4)
            result["checks"]["arm_stops_when_disabled"] = len(commands) == count
            result["tool_drift_after_disable_m"] = math.dist(stopped_position, xyz(tf("arm_tool_link").transform.translation))
            result["checks"]["tool_stays_stopped"] = result["tool_drift_after_disable_m"] < .002
            result["checks"]["gate_sends_zero_on_disable"] = "gated_twist" in state and all(abs(v) < 1e-9 for v in
                (*xyz(state["gated_twist"].twist.linear), *xyz(state["gated_twist"].twist.angular)))
            result["checks"]["bounded_arm_speed"] = bool(commands) and all(math.sqrt(sum(v*v for v in xyz(m.twist.linear))) <= .030001 for m in commands)
            result["approach_error_before_m"], result["approach_error_after_m"] = error, selected_error()
            result["checks"]["arm_moves_toward_standoff"] = result["approach_error_after_m"] < error
        assert all(result["checks"].values()), "One or more integration checks failed"
        result["passed"] = True
    except Exception as error:
        result["passed"], result["error"] = False, str(error)
    finally:
        if args.drive_test or args.prepare_drive_m:
            base.publish(Twist())
        if args.approach_test and enable.service_is_ready():
            call(enable, SetBool.Request(data=False))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2))
        node.destroy_node()
        rclpy.shutdown()
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
