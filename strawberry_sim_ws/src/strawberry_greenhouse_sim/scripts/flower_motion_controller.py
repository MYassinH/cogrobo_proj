#!/usr/bin/env python3
"""Locked world target -> stand-off -> tip-held alignment -> straight flower approach.

All trajectories are collision checked by MoveIt. Servo is paused while this
node owns the arm; the shared gate acknowledges and independently watches that
ownership and the execution goal UUID. Occlusion never changes a locked pose.
"""

import json
import math
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, TransformStamped
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, OrientationConstraint, PositionConstraint
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPositionFK
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger
from strawberry_vision_msgs.msg import FlowerDetection, FlowerDetectionArray
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
from unique_identifier_msgs.msg import UUID

from flower_geometry import Transform, compose, inverse, multiply_quaternions, rotate
from flower_motion import (PAL_GRIPPER_FRONT_OFFSET, LockedFlower, alignment_waypoints, norm, orientation_error,
                           pointing_orientation, scale_trajectory_from_tip, wrist_at_tip)
from flower_target import selected_target
from flower_transform import from_pose, from_tf


def pose_message(transform):
    result = Pose()
    result.position.x, result.position.y, result.position.z = transform.translation
    result.orientation.x, result.orientation.y, result.orientation.z, result.orientation.w = transform.rotation
    return result


class FlowerMotionController(Node):
    def __init__(self):
        super().__init__("strawberry_flower_approach_controller")
        p = self.declare_parameter
        self.fixed_frame = p("fixed_frame", "gazebo_world").value
        self.wrist_frame = p("ee_frame", "arm_tool_link").value
        self.tip_frame = p("tip_frame", "flower_contact_tip").value
        self.tip_reference_frame = p("tip_reference_frame", "gripper_grasping_frame").value
        # PAL visual finger front: gripper_link z=-0.22875; grasp frame z=-0.13.
        # This is the midpoint of the finger fronts, not the internal grasp origin.
        self.reference_from_tip = Transform(tuple(p("tip_offset_xyz", list(PAL_GRIPPER_FRONT_OFFSET)).value),
                                            (0., 0., 0., 1.))
        if self.tip_frame == self.tip_reference_frame:
            raise ValueError("Contact tip and reference must have different frame names")
        self.tip_broadcaster = StaticTransformBroadcaster(self)
        tip_tf = TransformStamped()
        tip_tf.header.stamp = self.get_clock().now().to_msg()
        tip_tf.header.frame_id, tip_tf.child_frame_id = self.tip_reference_frame, self.tip_frame
        tip_tf.transform.translation.x, tip_tf.transform.translation.y, tip_tf.transform.translation.z = self.reference_from_tip.translation
        tip_tf.transform.rotation.w = 1.
        self.tip_broadcaster.sendTransform(tip_tf)
        self.base_frame = p("planning_frame", "base_footprint").value
        self.group = p("planning_group", "arm").value
        self.standoff = float(p("standoff_m", .15).value)
        self.speed = float(p("positioning_speed_mps", .03).value)
        self.final_speed = float(p("approach_speed_mps", .005).value)
        self.tolerance = float(p("contact_tolerance_m", .003).value)
        self.motion_timeout = float(p("motion_timeout_sec", 180.).value)
        self.stage_timeout = float(p("stage_timeout_sec", 180.).value)
        if not (.01 <= self.standoff <= .5 and 0 < self.final_speed <= .01
                and self.final_speed <= self.speed <= .05 and .001 <= self.tolerance <= .01):
            raise ValueError("Invalid staged motion distances or speeds")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.cartesian = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.planner = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.fk = self.create_client(GetPositionFK, "/compute_fk")
        self.pause = self.create_client(Trigger, "/servo_node/stop_servo")
        self.resume = self.create_client(Trigger, "/servo_node/start_servo")
        self.execute = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.state_pub = self.create_publisher(String, "/strawberry/flower_motion_state", 10)
        self.stop_execution = self.create_publisher(String, "/trajectory_execution_event", 10)
        self.create_subscription(FlowerDetectionArray, "/flower_vision/flowers", self.on_flowers, 10)
        self.create_subscription(FlowerDetection, "/flower_vision/selected_target", self.on_selected, 10)
        self.create_subscription(Int32, "/flower_vision/select_id", self.on_request, 10)
        self.create_subscription(Bool, "/strawberry/flower_control_enabled", self.on_mode, 10)
        self.create_subscription(Bool, "/strawberry/flower_scene_ready", self.on_scene, 10)
        self.create_subscription(String, "/strawberry/flower_interlock_ack", self.on_ack, 10)
        self.lock = None
        self.locked_at = 0.
        self.manual_id = None
        self.mode_enabled = self.running = self.owns_arm = False
        self.saw_disabled = False
        self.phase, self.reason = "idle", "Select a flower; approach is disabled"
        self.stage = None
        self.session, self.goal_id, self.ack = "", "", ""
        self.job = self.goal_pending = self.goal_handle = self.goal_result = None
        self.cancel_requested = False
        self.last_stop_event = 0.
        self.servo_paused = False
        self.scene_at, self.scene_ready = 0., False
        self.tip = self.wrist = self.wrist_from_tip = self.world_from_base = None
        self.start_base = None
        self.stage_goal = None
        self.tip_distance = self.angle_error = None
        self.stage_started = self.motion_started = time.monotonic()
        self.last_clock = None
        self.last_state = -100.
        self.ready_trajectory = None
        self.retime_jobs = None
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_scene(self, message):
        self.scene_at, self.scene_ready = time.monotonic(), message.data

    def on_ack(self, message):
        self.ack = message.data

    def on_flowers(self, message):
        if self.lock is not None or self.owns_arm or self.manual_id is None:
            return
        for flower in message.flowers:
            if flower.id == self.manual_id:
                self.acquire(flower)
                break

    def on_selected(self, message):
        if self.lock is None and not self.owns_arm and self.manual_id is None:
            self.acquire(message)

    def acquire(self, message):
        try:
            contact, _, stamp = selected_target(message, self.fixed_frame, self.standoff,
                self.get_clock().now().nanoseconds / 1e9, .5, min_quality=.2,
                min_confidence=.5, check_motion_eligibility=False)
            if message.hits < 5:
                return
        except ValueError:
            return
        self.lock = LockedFlower.make(message.id, contact, self.standoff, stamp.nanoseconds/1e9)
        self.locked_at = time.monotonic()
        self.phase, self.reason = "ready", f"Flower {message.id} locked in {self.fixed_frame}; enable approach"

    def on_request(self, message):
        requested = message.data if message.data >= 0 else None
        if self.lock is not None and requested == self.lock.id:
            return
        if self.running or self.owns_arm:
            self.abort("Selection changed; motion cancelled. Re-enable for the new target")
        self.manual_id = requested
        self.lock = None
        if not self.owns_arm:
            self.phase, self.reason = "idle", "Waiting for a reliable observation of the requested flower"

    def on_mode(self, message):
        if not message.data:
            self.saw_disabled = True
        changed = message.data != self.mode_enabled
        self.mode_enabled = message.data
        if not changed:
            return
        if message.data and not self.saw_disabled:
            self.phase, self.reason = "blocked", "Disable and re-enable approach after controller startup"
            return
        if not message.data:
            self.abort("Approach disabled; restoring manual control", blocked=False)
            return
        if self.owns_arm:
            self.reason = "Previous motion is still stopping; disable and re-enable once stopped"
            return
        if self.lock is None:
            self.phase, self.reason = "blocked", "No locked target. Select a flower, then disable and re-enable"
            return
        try:
            self.update_pose()
            if not self.scene_ready or time.monotonic()-self.scene_at > 1.:
                raise ValueError("Corrected collision scene is not ready")
            if norm(tuple(a-b for a, b in zip(self.tip.translation, self.lock.standoff))) > .75:
                raise ValueError("Stand-off is more than 75 cm away; reposition the base")
        except (ValueError, TransformException) as error:
            self.phase, self.reason = "blocked", str(error)
            return
        self.start_base = self.world_from_base
        self.aligned_q = pointing_orientation(self.wrist.rotation, tuple(-v for v in self.lock.normal))
        self.base_aligned_q = self.aligned_q
        self.alignment_attempt = 0
        self.alignment_rolls = (0., -math.pi/2, math.pi/2, math.pi, -math.pi/4, math.pi/4, -3*math.pi/4, 3*math.pi/4)
        self.running, self.owns_arm, self.cancel_requested = True, True, False
        self.session, self.goal_id, self.ack = uuid.uuid4().hex, "", ""
        self.stage, self.phase = "positioning", "waiting_interlock"
        self.reason = "Acquiring exclusive arm control"
        self.motion_started = self.stage_started = time.monotonic()
        self.publish_state()

    def update_pose(self):
        message = self.buffer.lookup_transform(self.fixed_frame, self.wrist_frame, Time())
        stamp = Time.from_msg(message.header.stamp)
        age = (self.get_clock().now().nanoseconds - stamp.nanoseconds)/1e9
        if stamp.nanoseconds == 0 or not -.1 <= age <= .5:
            raise ValueError("Robot/localization transform is stale")
        self.wrist = from_tf(message)
        reference = from_tf(self.buffer.lookup_transform(self.wrist_frame, self.tip_reference_frame, Time()))
        self.wrist_from_tip = compose(reference, self.reference_from_tip)
        self.tip = compose(self.wrist, self.wrist_from_tip)
        self.world_from_base = from_tf(self.buffer.lookup_transform(self.fixed_frame, self.base_frame, stamp))
        if self.lock is not None:
            self.tip_distance = norm(tuple(a-b for a, b in zip(self.tip.translation, self.lock.contact.translation)))

    def queue(self, future, callback, timeout=15.):
        self.job = (future, callback, time.monotonic()+timeout)

    def abort(self, reason, blocked=True):
        self.running = False
        self.ready_trajectory = None
        self.retime_jobs = None
        critical_job = self.job is not None and self.job[1] in (self.paused, self.on_resumed)
        if not critical_job:
            self.job = None
        self.reason = reason
        self.phase = "blocked" if blocked else "ready" if self.lock else "idle"
        if self.owns_arm:
            self.cancel_requested = True
            if self.goal_pending is not None or self.goal_result is not None:
                self.stop_execution.publish(String(data="stop"))
                self.last_stop_event = time.monotonic()
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            if self.goal_pending is None and self.goal_result is None and not critical_job:
                self.release_arm()
        self.publish_state()

    def release_arm(self):
        if self.servo_paused:
            if not self.resume.service_is_ready():
                self.reason = "Servo restart service unavailable; arm remains locked"
                return
            if self.job is None:
                self.queue(self.resume.call_async(Trigger.Request()), self.on_resumed, 8.)
        else:
            self.owns_arm = False
            self.goal_id = ""
            self.cancel_requested = False

    def on_resumed(self, response):
        if not response.success:
            self.reason = "Servo could not restart: " + response.message
            return
        self.servo_paused = self.owns_arm = self.cancel_requested = False
        self.goal_id = ""
        self.publish_state()

    def paused(self, response):
        if not response.success:
            self.abort("Could not pause Servo: " + response.message)
            return
        self.servo_paused = True
        if self.cancel_requested:
            self.release_arm()
            return
        self.plan_stage()

    def plan_stage(self):
        self.update_pose()
        if self.stage == "positioning" and norm(tuple(a-b for a,b in zip(self.tip.translation, self.lock.standoff))) <= .005:
            self.stage = "aligning"
        if self.stage == "aligning" and orientation_error(self.wrist.rotation, self.aligned_q) <= .04:
            self.stage = "approaching"
        if self.stage == "approaching" and self.tip_distance <= self.tolerance:
            self.running = False
            self.phase, self.reason = "reached", "Fingertip centre reached the locked flower centre"
            self.release_arm()
            return
        if self.stage == "positioning":
            goal = wrist_at_tip(self.lock.standoff, self.wrist.rotation, self.wrist_from_tip)
            waypoints = [goal]
        elif self.stage == "aligning":
            waypoints = alignment_waypoints(self.lock.standoff, self.wrist.rotation, self.aligned_q, self.wrist_from_tip)
        else:
            # Fixed orientation and translation along the frozen normal only.
            waypoints = [wrist_at_tip(self.lock.contact.translation, self.aligned_q, self.wrist_from_tip)]
        self.stage_goal = waypoints[-1]
        request = GetCartesianPath.Request()
        request.header.frame_id = self.base_frame
        request.start_state.is_diff = True
        request.group_name, request.link_name = self.group, self.wrist_frame
        base_from_world = inverse(self.world_from_base)
        request.waypoints = [pose_message(compose(base_from_world, pose)) for pose in waypoints]
        self.step = .0015 if self.stage == "approaching" else .003
        request.max_step, request.jump_threshold = self.step, 2.
        request.revolute_jump_threshold, request.prismatic_jump_threshold = .3, .01
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = request.max_acceleration_scaling_factor = .1
        if not self.cartesian.service_is_ready():
            raise ValueError("MoveIt Cartesian planning service is unavailable")
        self.phase, self.reason = "planning_" + self.stage, "Checking the complete " + self.stage + " path"
        self.stage_started = time.monotonic()
        self.queue(self.cartesian.call_async(request), self.cartesian_ready, 20.)

    def cartesian_ready(self, response):
        if response.error_code.val != 1 or response.fraction < .999:
            if self.stage == "positioning":
                self.plan_connector()
                return
            # Blossom roll is unconstrained. Try alternative wrist rolls about
            # the SAME inward normal before asking the operator to reposition.
            if self.alignment_attempt + 1 < len(self.alignment_rolls):
                self.alignment_attempt += 1
                angle = self.alignment_rolls[self.alignment_attempt]
                inward = tuple(-v for v in self.lock.normal)
                roll = (*(v*math.sin(angle/2) for v in inward), math.cos(angle/2))
                self.aligned_q = multiply_quaternions(roll, self.base_aligned_q)
                self.stage = "aligning"
                self.plan_stage()
                return
            raise ValueError(f"Cannot complete {self.stage} path (fraction {response.fraction:.2f}); reposition the base")
        self.retime(response.solution)

    def plan_connector(self):
        """Fallback for a connector requiring joint-space posture changes."""
        if not self.planner.service_is_ready():
            raise ValueError("MoveIt motion planner is unavailable")
        goal = compose(inverse(self.world_from_base), self.stage_goal)
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name, motion.pipeline_id = self.group, "ompl"
        motion.start_state.is_diff = True
        motion.num_planning_attempts, motion.allowed_planning_time = 3, 8.
        motion.max_velocity_scaling_factor = motion.max_acceleration_scaling_factor = .1
        position = PositionConstraint()
        position.header.frame_id, position.link_name, position.weight = self.base_frame, self.wrist_frame, 1.
        # Constrain the actual fingertip, not the wrist origin: wrist orientation
        # tolerance otherwise amplifies endpoint error through the long tool offset.
        position.target_point_offset.x, position.target_point_offset.y, position.target_point_offset.z = self.wrist_from_tip.translation
        sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[.0015])
        position.constraint_region.primitives = [sphere]
        position.constraint_region.primitive_poses = [pose_message(compose(goal, self.wrist_from_tip))]
        orientation = OrientationConstraint()
        orientation.header.frame_id, orientation.link_name, orientation.weight = self.base_frame, self.wrist_frame, 1.
        orientation.orientation = pose_message(goal).orientation
        orientation.absolute_x_axis_tolerance = orientation.absolute_y_axis_tolerance = orientation.absolute_z_axis_tolerance = .04
        motion.goal_constraints = [Constraints(position_constraints=[position], orientation_constraints=[orientation])]
        self.reason = "Planning a collision-aware connector; it may curve around joint or collision limits"
        self.queue(self.planner.call_async(request), self.connector_ready, 20.)

    def connector_ready(self, response):
        result = response.motion_plan_response
        if result.error_code.val != 1 or len(result.trajectory.joint_trajectory.points) < 2:
            raise ValueError("No collision-free connector to this stand-off; reposition the base")
        # Preserve MoveIt's 10% joint profile and verify actual contact-tip speed
        # with FK before execution, including for a curved connector.
        self.retime(result.trajectory)

    def retime(self, trajectory):
        if not self.fk.service_is_ready():
            raise ValueError("Tool forward-kinematics service is unavailable")
        self.retime_trajectory = trajectory
        self.retime_jobs = [None] * len(trajectory.joint_trajectory.points)
        self.retime_next = 0
        self.retime_started = time.monotonic()
        self.dispatch_fk()
        self.reason = "Checking fingertip speed and preserving smooth joint timing"

    def dispatch_fk(self):
        pending = sum(future is not None and not future.done() for future in self.retime_jobs)
        points = self.retime_trajectory.joint_trajectory.points
        # ROS service readers commonly have depth 10. Flooding all trajectory
        # points at once can drop requests; keep at most four in flight.
        while self.retime_next < len(points) and pending < 4:
            point = points[self.retime_next]
            request = GetPositionFK.Request()
            request.header.frame_id = self.base_frame
            # MoveIt knows URDF links, not the virtual TF-only contact frame.
            request.fk_link_names = [self.tip_reference_frame]
            request.robot_state.is_diff = True
            request.robot_state.joint_state.name = self.retime_trajectory.joint_trajectory.joint_names
            request.robot_state.joint_state.position = point.positions
            self.retime_jobs[self.retime_next] = self.fk.call_async(request)
            self.retime_next += 1
            pending += 1

    def retiming_ready(self):
        poses = []
        for future in self.retime_jobs:
            result = future.result()
            if result.error_code.val != 1 or len(result.pose_stamped) != 1:
                raise ValueError("Cannot verify fingertip trajectory timing")
            poses.append(compose(from_pose(result.pose_stamped[0].pose), self.reference_from_tip))
        self.retime_jobs = None
        speed = self.final_speed if self.stage == "approaching" else self.speed
        self.prepare_execution(scale_trajectory_from_tip(self.retime_trajectory, poses, speed))

    def prepare_execution(self, trajectory):
        self.ready_trajectory = trajectory
        self.goal_id = uuid.uuid4().hex
        self.ack = ""
        self.phase = "waiting_execution_interlock"
        self.publish_state()

    def begin_execution(self):
        if not self.execute.server_is_ready():
            raise ValueError("MoveIt execution action is unavailable")
        self.goal_pending = self.execute.send_goal_async(
            ExecuteTrajectory.Goal(trajectory=self.ready_trajectory), goal_uuid=UUID(uuid=list(bytes.fromhex(self.goal_id))))
        self.ready_trajectory = None
        self.phase, self.reason = self.stage, self.stage.capitalize() + ": locked flower " + str(self.lock.id)
        self.stage_started = time.monotonic()

    def execution_done(self, result):
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code.val != 1:
            raise ValueError(f"MoveIt execution stopped (status {result.status}, code {result.result.error_code.val})")
        self.update_pose()
        if self.stage == "positioning":
            if norm(tuple(a-b for a, b in zip(self.tip.translation, self.lock.standoff))) > .008:
                raise ValueError("Stand-off endpoint was not reached")
            self.stage = "aligning"
        elif self.stage == "aligning":
            self.angle_error = orientation_error(self.wrist.rotation, self.aligned_q)
            if self.angle_error > .06 or norm(tuple(a-b for a, b in zip(self.tip.translation, self.lock.standoff))) > .008:
                raise ValueError("Alignment endpoint was not reached")
            self.stage = "approaching"
        else:
            if self.tip_distance > self.tolerance:
                raise ValueError(f"Final tip error {self.tip_distance:.4f} m exceeds tolerance")
            self.running = False
            self.phase, self.reason = "reached", "Fingertip centre reached the locked flower centre"
            self.release_arm()
            return
        self.plan_stage()

    def poll_execution(self):
        if self.goal_pending is not None and self.goal_pending.done():
            future, self.goal_pending = self.goal_pending, None
            self.goal_handle = future.result()
            if not self.goal_handle.accepted:
                self.goal_handle = None
                raise ValueError("MoveIt rejected the execution goal")
            self.goal_result = self.goal_handle.get_result_async()
            if self.cancel_requested:
                self.goal_handle.cancel_goal_async()
        if self.goal_result is not None and self.goal_result.done():
            future, self.goal_result = self.goal_result, None
            self.goal_handle = None
            if self.cancel_requested:
                self.release_arm()
            else:
                self.execution_done(future.result())

    def tick(self):
        now = time.monotonic()
        try:
            if self.cancel_requested and (self.goal_pending is not None or self.goal_result is not None) and now-self.last_stop_event > .2:
                self.stop_execution.publish(String(data="stop"))
                self.last_stop_event = now
            self.poll_execution()
            if self.retime_jobs is not None:
                self.dispatch_fk()
                if all(future is not None and future.done() for future in self.retime_jobs):
                    self.retiming_ready()
                elif now-self.retime_started > 15.:
                    raise ValueError("Forward-kinematics timing verification timed out")
            if self.job is not None:
                future, callback, deadline = self.job
                if future.done():
                    self.job = None
                    callback(future.result())
                elif now > deadline:
                    self.job = None
                    raise ValueError("Timed out waiting for a robot service")
            clock = self.get_clock().now().nanoseconds / 1e9
            if self.last_clock is not None and clock < self.last_clock - .1:
                self.lock = None
                raise ValueError("Simulation clock reset; target lock cleared")
            self.last_clock = clock
            try:
                self.update_pose()
            except (TransformException, ValueError):
                if self.running:
                    raise
            if self.running:
                if self.lock is None:
                    raise ValueError("Target lock was cleared")
                if now-self.motion_started > self.motion_timeout:
                    raise ValueError("Automatic approach timed out; disable and re-enable to retry")
                if not self.scene_ready or now-self.scene_at > 1.:
                    raise ValueError("Collision-scene updates were lost")
                if norm(tuple(a-b for a,b in zip(self.start_base.translation, self.world_from_base.translation))) > .01 or orientation_error(self.start_base.rotation, self.world_from_base.rotation) > .02:
                    raise ValueError("Base moved during arm motion; stop the base and re-enable")
                if now-self.stage_started > self.stage_timeout:
                    raise ValueError("Motion stage timed out")
                if self.phase == "waiting_interlock" and self.ack == self.session + ":":
                    if not self.pause.service_is_ready():
                        raise ValueError("Servo pause service is unavailable")
                    self.phase = "pausing_servo"
                    self.queue(self.pause.call_async(Trigger.Request()), self.paused, 8.)
                elif self.phase == "waiting_execution_interlock" and self.ack == self.session + ":" + self.goal_id:
                    self.begin_execution()
            elif self.cancel_requested and self.goal_pending is None and self.goal_result is None and self.job is None:
                self.release_arm()
        except (ValueError, TransformException, RuntimeError) as error:
            self.abort(str(error))
        if now-self.last_state >= .1:
            self.publish_state()

    def publish_state(self):
        self.last_state = time.monotonic()
        state = {"phase": self.phase, "reason": self.reason, "enabled": self.mode_enabled,
                 "trajectoryActive": self.owns_arm, "session": self.session, "goalId": self.goal_id,
                 "target": self.lock.as_dict() if self.lock else None,
                 "tipFrame": self.tip_frame, "tipPosition": list(self.tip.translation) if self.tip else None,
                 "tipReferenceFrame": self.tip_reference_frame,
                 "tipOffset": list(self.reference_from_tip.translation),
                 "distanceToFlower": self.tip_distance if self.tip_distance is not None else -1.,
                 "alignmentError": self.angle_error if self.angle_error is not None else -1.,
                 "stamp": self.get_clock().now().nanoseconds / 1e9}
        self.state_pub.publish(String(data=json.dumps(state, allow_nan=False)))


def main():
    rclpy.init()
    node = FlowerMotionController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.abort("Controller shutting down")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
