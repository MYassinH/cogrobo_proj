#!/usr/bin/env python3
"""Locked world target -> stand-off -> tip-held alignment -> straight flower approach.

All trajectories are collision checked by MoveIt. Servo is paused while this
node owns the arm; the shared gate acknowledges and independently watches that
ownership and the execution goal UUID. Occlusion never changes a locked pose.
"""

import json
from dataclasses import replace
import math
import time
import uuid
import threading
from concurrent.futures import ProcessPoolExecutor
from collections import deque
import multiprocessing

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, TransformStamped
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, OrientationConstraint, PositionConstraint, JointConstraint
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPositionFK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, Int32, String
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from strawberry_vision_msgs.msg import FlowerDetection, FlowerDetectionArray
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
from unique_identifier_msgs.msg import UUID

from flower_geometry import Transform, compose, inverse, multiply_quaternions, rotate
from flower_motion import (PAL_GRIPPER_FRONT_OFFSET, LockedFlower, alignment_waypoints, norm, orientation_error,
                           pointing_orientation, scale_trajectory_from_tip, wrist_at_tip)
from flower_target import selected_target
from flower_workspace import flower_radius,entry_point,entry_ready
from flower_posture import ArmPosture
from flower_preparation import initialize_preparation_worker,search_in_process
from flower_transform import from_pose, from_tf


def haptic_joint_timing_scale(node):
    """Reach URDF planning rates only for the requested fast haptic sequence."""
    return 1. if getattr(node,"haptic_preparing",False) and getattr(node,"haptic_hemisphere",False) else .1


def pose_message(transform):
    result = Pose()
    result.position.x, result.position.y, result.position.z = transform.translation
    result.orientation.x, result.orientation.y, result.orientation.z, result.orientation.w = transform.rotation
    return result


def haptic_joint_constraints(model, extra_reserve=0.):
    if model is None:return []
    constraints=[]
    for name,lo,hi in zip(model.names,model.lower,model.upper):
        middle=float((lo+hi)/2.);tolerance=float((hi-lo)/2.-extra_reserve)
        constraints.append(JointConstraint(joint_name=name,position=middle,
            tolerance_above=tolerance,tolerance_below=tolerance,weight=1.))
    return constraints


def haptic_endpoint_safe(model, trajectory, extra_reserve=.015):
    if model is None:return True
    points=trajectory.joint_trajectory.points
    if not points:return False
    positions=dict(zip(trajectory.joint_trajectory.joint_names,points[-1].positions))
    return all(name in positions and math.isfinite(positions[name]) and
               lo+extra_reserve<=positions[name]<=hi-extra_reserve
               for name,lo,hi in zip(model.names,model.lower,model.upper))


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
        self.preparation_validity = self.create_client(GetStateValidity, '/check_state_validity')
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
        self.haptic_joint_model=None
        self.haptic_joints={};self.haptic_joints_at=-100.
        self.haptic_worker=None;self.haptic_stop=threading.Event()
        self.haptic_mp_context=multiprocessing.get_context('spawn')
        self.haptic_cancel_generation=self.haptic_mp_context.Value('Q',0)
        self.haptic_seed_cache=[];self.haptic_candidates=[];self.haptic_route={}
        self.haptic_route_prepared=False
        self.haptic_revoked=deque(maxlen=128)
        self.create_subscription(JointState,'/joint_states',self.on_haptic_joints,qos_profile_sensor_data)
        self.create_subscription(String,'/robot_description',self.on_haptic_description,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.haptic_preparing=False;self.haptic_prepared=False
        self.haptic_session='';self.haptic_seen=-100.;self.haptic_original_lock=None;self.haptic_margin=.002
        self.actual_mode={};self.actual_mode_at=-100.
        self.create_subscription(String,'/strawberry/control_mode',self.on_actual_mode,10)
        self.create_subscription(String,'/strawberry/haptic_prepare_request',self.on_haptic_prepare,10)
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
        self.pose_stamp = 0.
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
        self.lock = LockedFlower.make(message.id, contact, self.standoff, stamp.nanoseconds/1e9,
                                      getattr(message,'diameter',0.))
        self.completed_workspace=None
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

    def on_haptic_description(self,message):
        try:
            self.haptic_joint_model=ArmPosture(message.data)
            self.haptic_seed_cache=[]
        except Exception as error:
            self.haptic_joint_model=None
            self.get_logger().warn('Touch X handover joint model unavailable: '+str(error))

    def on_haptic_joints(self,message):
        self.haptic_joints.update(zip(message.name,message.position))
        self.haptic_joints_at=time.monotonic()

    def on_actual_mode(self,message):
        try:
            value=json.loads(message.data)
            if not isinstance(value,dict):return
            self.actual_mode=value;self.actual_mode_at=time.monotonic()
        except (ValueError,TypeError):pass

    def stop_haptic_prepare(self,reason):
        if not self.haptic_preparing:return
        self.revoke_haptic_session(self.haptic_session)
        self.haptic_preparing=False;self.haptic_prepared=False;self.mode_enabled=False
        self.abort(reason,blocked=False)
        if self.lock is not None and self.haptic_original_lock is not None and self.lock.id==self.haptic_original_lock.id:
            self.lock=self.haptic_original_lock
        self.haptic_original_lock=None

    def revoke_haptic_session(self,session):
        if not hasattr(self,'haptic_revoked'):self.haptic_revoked=deque(maxlen=128)
        if session and session not in self.haptic_revoked:self.haptic_revoked.append(session)

    def on_haptic_prepare(self,message):
        try:
            request=json.loads(message.data);session=request['session']
            if type(request['enabled']) is not bool or not isinstance(session,str) or len(bytes.fromhex(session))!=16:return
            hemisphere=request.get('hemisphereConstraint',False)
            if type(hemisphere) is not bool:return
            now=time.monotonic()
            if not request['enabled']:
                self.revoke_haptic_session(session)
                if session==self.haptic_session:self.stop_haptic_prepare('Touch X deactivated; stopping preparation')
                return
            if session in getattr(self,'haptic_revoked',()):return
            if self.actual_mode.get('mode')!='assisted' or self.actual_mode.get('pending') or now-self.actual_mode_at>.5:return
            seen=float(request['targetLastSeen']);margin=float(request.get('contactMargin',.002))
            if not math.isfinite(margin) or not 0.<=margin<=.05:return
            if not math.isfinite(seen) or self.lock is None or type(request['targetId']) is not int or request['targetId']!=self.lock.id or abs(seen-self.lock.last_seen)>1e-5:return
            if self.haptic_preparing:
                if session==self.haptic_session:self.haptic_seen=now
                return
            if self.owns_arm or self.running or self.mode_enabled:return
            if self.haptic_joint_model is None:
                self.reason='Waiting for Touch X handover joint limits'
                return
            if hemisphere:flower_radius(self.lock.as_dict())
            self.haptic_hemisphere=hemisphere
            self.completed_workspace=None
            self.update_pose()
            self.haptic_original_lock=self.lock
            normal=self.lock.normal;center=self.lock.contact.translation
            distance=sum((a-b)*n for a,b,n in zip(self.tip.translation,center,normal))
            marker=tuple(c+distance*n for c,n in zip(center,normal))
            self.haptic_floor=min(margin,distance)
            self.lock=replace(self.lock,standoff=marker)
            self.haptic_session=session;self.haptic_seen=now;self.haptic_prepared=False;self.haptic_margin=margin
            self.haptic_stop=threading.Event();self.haptic_candidates=[];self.haptic_route={}
            self.haptic_route_prepared=False
            self.haptic_preparing=True
            self.on_mode(Bool(data=True))
        except (ValueError,KeyError,TypeError,TransformException) as error:
            self.reason='Touch X preparation: '+str(error)

    def finish_haptic_prepare(self):
        self.update_pose()
        self.angle_error=orientation_error(self.wrist.rotation,self.aligned_q)
        if self.angle_error>.06 or norm(tuple(a-b for a,b in zip(self.tip.translation,self.lock.standoff)))>.008:
            raise ValueError('Normal preparation endpoint was not reached')
        self.running=False;self.haptic_prepared=True
        if getattr(self,'haptic_hemisphere',False) and not entry_ready(self.lock.as_dict(),self.tip.translation,self.haptic_margin):
            self.haptic_prepared=False
            raise ValueError('Tool has not entered the flower hemisphere; handover remains blocked')
        self.phase='prepared';self.reason=('Tool is normal and inside the flower hemisphere; ready for Touch X'
            if getattr(self,'haptic_hemisphere',False) else 'Blue marker reached and tool normal; ready for Touch X translation')
        if getattr(self,'haptic_hemisphere',False):
            t=self.lock.as_dict()
            self.completed_workspace={'shape':'hemisphere','center':t['position'],'normal':t['normal'],
                'radius':flower_radius(t),'flowerDiameter':t['diameter'],'visible':True,
                'entry':entry_point(t,self.haptic_margin),'targetId':t['id'],'targetLastSeen':t['lastSeen']}
        self.release_arm()

    def on_mode(self, message):
        if getattr(self,'haptic_preparing',False) and not message.data:return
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
        self.haptic_connector_attempt = 0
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
        self.pose_stamp = stamp.nanoseconds/1e9
        if self.lock is not None:
            self.tip_distance = norm(tuple(a-b for a, b in zip(self.tip.translation, self.lock.contact.translation)))

    def queue(self, future, callback, timeout=15.):
        self.job = (future, callback, time.monotonic()+timeout)

    def abort(self, reason, blocked=True):
        stop=getattr(self,'haptic_stop',None)
        if stop is not None:stop.set()
        generation=getattr(self,'haptic_cancel_generation',None)
        if generation is not None:generation.value+=1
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
        if (getattr(self,'haptic_preparing',False) and self.stage=='positioning'
                and not getattr(self,'haptic_route_prepared',False)):
            self.start_haptic_route()
            return
        if self.stage == "positioning" and not getattr(self,"haptic_preparing",False) and norm(tuple(a-b for a,b in zip(self.tip.translation, self.lock.standoff))) <= .005:
            self.stage = "aligning"
        if self.stage == "aligning" and orientation_error(self.wrist.rotation, self.aligned_q) <= .04:
            self.stage = "approaching"
        if getattr(self,'haptic_preparing',False) and self.stage=="approaching":
            if not getattr(self,'haptic_hemisphere',False):
                self.finish_haptic_prepare()
                return
            self.lock=replace(self.lock,standoff=entry_point(self.lock.as_dict(),self.haptic_margin))
            if (entry_ready(self.lock.as_dict(),self.tip.translation,self.haptic_margin) and
                    norm(tuple(a-b for a,b in zip(self.tip.translation,self.lock.standoff)))<=.005):
                self.finish_haptic_prepare()
                return
        if self.stage == "approaching" and not getattr(self,'haptic_preparing',False) and self.tip_distance <= self.tolerance:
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
            contact=(self.lock.standoff if getattr(self,'haptic_preparing',False) and
                getattr(self,'haptic_hemisphere',False) else self.lock.contact.translation)
            waypoints = [wrist_at_tip(contact, self.aligned_q, self.wrist_from_tip)]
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
        if getattr(self,'haptic_preparing',False):
            request.path_constraints.position_constraints=[self.haptic_plane_constraint()]
            request.path_constraints.joint_constraints=haptic_joint_constraints(getattr(self,"haptic_joint_model",None))
        request.max_velocity_scaling_factor = request.max_acceleration_scaling_factor = haptic_joint_timing_scale(self)
        if not self.cartesian.service_is_ready():
            raise ValueError("MoveIt Cartesian planning service is unavailable")
        self.phase, self.reason = "planning_" + self.stage, "Checking the complete " + self.stage + " path"
        self.stage_started = time.monotonic()
        self.queue(self.cartesian.call_async(request), self.cartesian_ready, 20.)

    def start_haptic_route(self):
        """Find a usable normal posture BEFORE committing to a positioning path."""
        import numpy as np
        if time.monotonic()-self.haptic_joints_at>.20:
            raise ValueError('Waiting for fresh arm joints before normal planning')
        model=self.haptic_joint_model;positions=dict(self.haptic_joints)
        if not all(name in positions for name in model.names):
            raise ValueError('Waiting for complete arm joints before normal planning')
        q=np.asarray([positions[name] for name in model.names])
        if (norm(tuple(a-b for a,b in zip(self.tip.translation,self.lock.standoff)))<=.005
                and orientation_error(self.wrist.rotation,self.aligned_q)<=.04
                and np.min(model.margins(q))>=.015):
            self.stage='aligning'
            if getattr(self,'haptic_hemisphere',False):
                self.stage='approaching';self.plan_stage()
            else:self.finish_haptic_prepare()
            return
        root=from_tf(self.buffer.lookup_transform(self.fixed_frame,'base_link',Time()))
        local_wrist=compose(inverse(root),self.wrist);T,_=model.pose(positions)
        if (math.dist(T[:3,3],local_wrist.translation)>.003 or
                sum(a*b for a,b in zip(T[:3,0],rotate(local_wrist.rotation,(1.,0.,0.))))<.999):
            raise ValueError('Arm joints and transform disagree; preparation stopped')
        requested=sum((p-c)*n for p,c,n in zip(self.lock.standoff,self.lock.contact.translation,self.lock.normal))
        preferred=self.standoff
        if getattr(self,'haptic_hemisphere',False):
            # Prefer a normal marker just outside the dome, so the unchanged
            # slow entry speed fits within the existing total motion deadline.
            requested=preferred=max(.05,flower_radius(self.lock.as_dict())+.01)
        self.haptic_seed_state=positions
        self.haptic_clock_start=self.get_clock().now().nanoseconds/1e9
        self.haptic_wall_start=time.monotonic()
        if self.haptic_worker is None:
            self.haptic_worker=ProcessPoolExecutor(max_workers=1,mp_context=self.haptic_mp_context,
                initializer=initialize_preparation_worker,initargs=(self.haptic_cancel_generation,))
        generation=self.haptic_cancel_generation.value
        future=self.haptic_worker.submit(search_in_process,generation,model,positions,self.wrist_from_tip.translation,
            root,self.lock.contact.translation,self.lock.normal,requested,preferred,self.haptic_margin,
            tuple(self.haptic_seed_cache),20.)
        self.phase='planning_positioning';self.reason='Checking reachable normal postures and arm clearance'
        self.stage_started=time.monotonic()
        self.queue(future,self.haptic_candidates_ready,25.)

    def haptic_candidates_ready(self,result):
        self.haptic_candidates=result['candidates'];self.haptic_candidate_index=-1
        self.haptic_route={'requestedDistance':result['requested_distance'],'ikAttempts':result['attempts'],
            'ikSeconds':result['seconds'],'candidates':len(self.haptic_candidates),'rejected':[]}
        self.try_next_haptic_candidate()

    def try_next_haptic_candidate(self):
        self.haptic_candidate_index+=1
        if self.haptic_candidate_index>=len(self.haptic_candidates):
            raise ValueError('No verified normal approach from this base pose; reposition the base and retry')
        self.haptic_candidate=self.haptic_candidates[self.haptic_candidate_index]
        candidate=self.haptic_candidate
        self.haptic_route.update(candidate=self.haptic_candidate_index+1,standOff=candidate.distance,
            endpointJointMargin=candidate.margin,taskCondition=candidate.condition)
        self.haptic_candidate_state=dict(self.haptic_seed_state)
        self.haptic_candidate_state.update(zip(self.haptic_joint_model.names,candidate.joints))
        request=GetStateValidity.Request();request.group_name=self.group
        request.robot_state.is_diff=True
        request.robot_state.joint_state.name=list(self.haptic_candidate_state)
        request.robot_state.joint_state.position=[float(v) for v in self.haptic_candidate_state.values()]
        request.constraints.joint_constraints=haptic_joint_constraints(self.haptic_joint_model,.015)
        if not self.preparation_validity.service_is_ready():raise ValueError('Normal-pose collision service is unavailable')
        self.phase='planning_positioning';self.reason='Checking candidate normal posture against the current collision scene'
        self.queue(self.preparation_validity.call_async(request),self.haptic_candidate_validated,8.)

    def reject_haptic_candidate(self,reason):
        self.haptic_route['rejected'].append({'candidate':self.haptic_candidate_index+1,'reason':reason})
        self.try_next_haptic_candidate()

    def haptic_candidate_validated(self,response):
        if not response.valid:
            self.reject_haptic_candidate('Normal endpoint collides or violates its joint reserve');return
        candidate=self.haptic_candidate
        request=GetCartesianPath.Request();request.header.frame_id=self.base_frame
        request.start_state.is_diff=True
        request.start_state.joint_state.name=list(self.haptic_candidate_state)
        request.start_state.joint_state.position=[float(v) for v in self.haptic_candidate_state.values()]
        request.group_name=self.group;request.link_name=self.wrist_frame
        contact=tuple(c+self.haptic_margin*n for c,n in zip(self.lock.contact.translation,self.lock.normal))
        wrist=wrist_at_tip(contact,candidate.wrist.rotation,self.wrist_from_tip)
        request.waypoints=[pose_message(compose(inverse(self.world_from_base),wrist))]
        request.max_step=.003;request.jump_threshold=2.
        request.revolute_jump_threshold=.3;request.prismatic_jump_threshold=.01
        request.avoid_collisions=True
        request.path_constraints.joint_constraints=haptic_joint_constraints(self.haptic_joint_model)
        request.path_constraints.position_constraints=[self.haptic_plane_constraint()]
        request.max_velocity_scaling_factor=request.max_acceleration_scaling_factor=haptic_joint_timing_scale(self)
        if not self.cartesian.service_is_ready():raise ValueError('MoveIt Cartesian planning service is unavailable')
        self.reason='Checking the normal approach to the existing contact margin before positioning'
        self.queue(self.cartesian.call_async(request),self.haptic_approach_ready,20.)

    def haptic_approach_ready(self,response):
        if (response.error_code.val!=1 or response.fraction<.999 or
                not haptic_endpoint_safe(self.haptic_joint_model,response.solution,0.)):
            self.reject_haptic_candidate('The full normal approach is not valid within current limits');return
        self.haptic_route['approachFraction']=response.fraction
        candidate=self.haptic_candidate;request=GetMotionPlan.Request();motion=request.motion_plan_request
        motion.group_name=self.group;motion.pipeline_id='ompl';motion.start_state.is_diff=True
        motion.num_planning_attempts=2;motion.allowed_planning_time=3.
        motion.max_velocity_scaling_factor=motion.max_acceleration_scaling_factor=haptic_joint_timing_scale(self)
        motion.goal_constraints=[Constraints(joint_constraints=[JointConstraint(joint_name=name,position=float(q),
            tolerance_above=.0002,tolerance_below=.0002,weight=1.) for name,q in zip(self.haptic_joint_model.names,candidate.joints)])]
        motion.path_constraints.joint_constraints=haptic_joint_constraints(self.haptic_joint_model)
        motion.path_constraints.position_constraints=[self.haptic_plane_constraint()]
        if not self.planner.service_is_ready():raise ValueError('MoveIt motion planner is unavailable')
        self.reason='Planning a collision-checked connector to a verified normal posture'
        self.queue(self.planner.call_async(request),self.haptic_connector_ready,15.)

    def haptic_connector_ready(self,response):
        result=response.motion_plan_response;points=result.trajectory.joint_trajectory.points
        if result.error_code.val!=1 or not points or not haptic_endpoint_safe(self.haptic_joint_model,result.trajectory):
            self.reject_haptic_candidate('MoveIt could not verify the connector');return
        candidate=self.haptic_candidate
        self.lock=replace(self.lock,standoff=candidate.marker)
        self.aligned_q=self.base_aligned_q=candidate.wrist.rotation
        self.haptic_route_prepared=True
        self.haptic_route['adjustedStandOff']=abs(candidate.distance-self.haptic_route['requestedDistance'])>.004
        self.haptic_seed_cache=([candidate.joints]+self.haptic_seed_cache)[:12]
        if len(points)<2:
            self.stage='aligning';self.plan_stage();return
        self.stage='positioning';self.retime(result.trajectory)

    def cartesian_ready(self, response):
        unsafe_handover=(getattr(self,'haptic_preparing',False) and
            not haptic_endpoint_safe(getattr(self,'haptic_joint_model',None),response.solution))
        if response.error_code.val != 1 or response.fraction < .999 or unsafe_handover:
            if (getattr(self,'haptic_preparing',False) and getattr(self,'haptic_hemisphere',False)
                    and self.stage=='approaching'):
                self.haptic_route_prepared=False
                self.reject_haptic_candidate('Cannot verify the hemisphere entry path');return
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
        if (getattr(self,'haptic_preparing',False) and self.stage=='positioning'
                and len(response.solution.joint_trajectory.points)<2):
            self.stage='aligning';self.plan_stage();return
        self.retime(response.solution)

    def haptic_plane_constraint(self):
        """Constrain the actual fingertip to the allowed side of the flower."""
        normal=self.lock.normal;center=self.lock.contact.translation
        start_distance=sum((p-c)*n for p,c,n in zip(self.tip.translation,center,normal))
        floor=getattr(self,'haptic_floor',min(self.haptic_margin,start_distance))
        # Match the existing FK verifier's micrometre numerical tolerance.
        floor-=1e-6
        box_center=tuple(c+(floor+1.)*n for c,n in zip(center,normal))
        # Align box +Z with the flower normal, then express it in planning frame.
        x_to_normal=pointing_orientation((0.,0.,0.,1.),normal)
        z_to_x=(0.,math.sin(math.pi/4),0.,math.cos(math.pi/4))
        rotation=multiply_quaternions(x_to_normal,z_to_x)
        box=type(self.tip)(box_center,rotation)
        constraint=PositionConstraint()
        constraint.header.frame_id=self.base_frame
        constraint.link_name=self.wrist_frame;constraint.weight=1.
        constraint.target_point_offset.x,constraint.target_point_offset.y,constraint.target_point_offset.z=self.wrist_from_tip.translation
        constraint.constraint_region.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[4.,4.,2.])]
        constraint.constraint_region.primitive_poses=[pose_message(compose(inverse(self.world_from_base),box))]
        return constraint

    def plan_connector(self):
        """Fallback for a connector requiring joint-space posture changes."""
        if not self.planner.service_is_ready():
            raise ValueError("MoveIt motion planner is unavailable")
        if getattr(self,'haptic_preparing',False):
            self.haptic_connector_attempt = getattr(self,'haptic_connector_attempt',0)+1
        goal = compose(inverse(self.world_from_base), self.stage_goal)
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name, motion.pipeline_id = self.group, "ompl"
        motion.start_state.is_diff = True
        motion.num_planning_attempts, motion.allowed_planning_time = 3, 8.
        motion.max_velocity_scaling_factor = motion.max_acceleration_scaling_factor = haptic_joint_timing_scale(self)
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
        if getattr(self,'haptic_preparing',False) and self.stage=='positioning':
            # Reach the marker first; allow posture/orientation changes here.
            # The following stage acquires the flower-normal orientation.
            motion.goal_constraints = [Constraints(position_constraints=[position])]
        if getattr(self,'haptic_preparing',False):
            motion.path_constraints.position_constraints=[self.haptic_plane_constraint()]
            model=getattr(self,'haptic_joint_model',None)
            motion.path_constraints.joint_constraints=haptic_joint_constraints(model)[:-1]
            for goal_constraint in motion.goal_constraints:
                # Leave wrist roll free for MoveIt's position IK sampler.
                # The final endpoint check still verifies all seven joints.
                goal_constraint.joint_constraints=haptic_joint_constraints(model,.02)[:-1]
        self.reason = "Planning a collision-aware connector; it may curve around joint or collision limits"
        self.queue(self.planner.call_async(request), self.connector_ready, 20.)

    def connector_ready(self, response):
        result = response.motion_plan_response
        unsafe_handover=(getattr(self,'haptic_preparing',False) and
            not haptic_endpoint_safe(getattr(self,'haptic_joint_model',None),result.trajectory))
        if (getattr(self,'haptic_preparing',False) and result.error_code.val==1 and not unsafe_handover
                and len(result.trajectory.joint_trajectory.points)==1):
            self.stage='aligning';self.plan_stage();return
        if result.error_code.val != 1 or len(result.trajectory.joint_trajectory.points) < 2 or unsafe_handover:
            # Sampling can produce a path rejected by MoveIt's dense final
            # validation. Retry only opt-in haptic preparation, without moving
            # or relaxing constraints, under the same owner and watchdogs.
            if (getattr(self,'haptic_preparing',False) and self.stage=='positioning'
                    and getattr(self,'haptic_connector_attempt',3)<3):
                self.plan_connector()
                return
            raise ValueError("No collision-free connector to this stand-off; reposition the base")
        # Preserve MoveIt's planned joint profile and verify actual contact-tip speed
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
        if getattr(self,'haptic_preparing',False):
            normal=self.lock.normal;center=self.lock.contact.translation
            # Use the actual Assisted margin supplied by the adapter. Preparation stays
            # on the current side of the flower plane; no inward path shortcut.
            floor=getattr(self,'haptic_floor',min(self.haptic_margin,sum((p-c)*n for p,c,n in zip(self.tip.translation,center,normal))))
            for pose in poses:
                world=compose(self.world_from_base,pose)
                if sum((p-c)*n for p,c,n in zip(world.translation,center,normal))<floor-1e-6:
                    raise ValueError('Haptic preparation path crosses the flower contact plane')
        automatic_factor=50. if getattr(self,'haptic_preparing',False) and getattr(self,'haptic_hemisphere',False) else 1.
        speed = (self.final_speed if self.stage == "approaching" else self.speed)*automatic_factor
        if getattr(self,'haptic_preparing',False):
            self.haptic_route=dict(getattr(self,'haptic_route',{}),automaticSpeedFactor=automatic_factor,automaticTipSpeed=speed,plannerJointScaling=haptic_joint_timing_scale(self))
        angular_speed=.2*(haptic_joint_timing_scale(self)/.1)
        trajectory=scale_trajectory_from_tip(self.retime_trajectory, poses, speed,angular_speed=angular_speed)
        if getattr(self,'haptic_preparing',False):self.haptic_route['automaticAngularSpeed']=angular_speed
        if getattr(self,'haptic_preparing',False) and getattr(self,'haptic_candidates',None):
            elapsed=time.monotonic()-self.haptic_wall_start
            simulated=self.get_clock().now().nanoseconds/1e9-self.haptic_clock_start
            rtf=min(1.,max(.05,simulated/max(elapsed,1e-6)))
            duration=trajectory.joint_trajectory.points[-1].time_from_start
            estimate=(duration.sec+duration.nanosec/1e9)/rtf
            self.haptic_route['estimatedExecutionSeconds']=estimate
            self.haptic_route['automaticSpeedFactor']=automatic_factor
            entry_seconds=0.
            if getattr(self,'haptic_hemisphere',False) and self.stage!='approaching':
                entry=entry_point(self.lock.as_dict(),self.haptic_margin)
                entry_height=sum((p-c)*n for p,c,n in zip(entry,self.lock.contact.translation,self.lock.normal))
                entry_seconds=1.25*max(0.,self.haptic_candidate.distance-entry_height)/(self.final_speed*automatic_factor*rtf)
            self.haptic_route['estimatedRemainingEntrySeconds']=entry_seconds
            if time.monotonic()-self.motion_started+estimate+entry_seconds+5.>self.motion_timeout:
                self.haptic_route_prepared=False
                self.reject_haptic_candidate('Connector would exceed the existing motion timeout');return
        self.prepare_execution(trajectory)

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
            if getattr(self,'haptic_preparing',False) and not getattr(self,'haptic_hemisphere',False):
                self.finish_haptic_prepare()
                return
            self.stage = "approaching"
        else:
            if getattr(self,'haptic_preparing',False) and getattr(self,'haptic_hemisphere',False):
                self.finish_haptic_prepare()
                return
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
            if getattr(self,'haptic_preparing',False) and (now-self.haptic_seen>.3 or now-self.actual_mode_at>.5 or
                    self.actual_mode.get('mode')!='assisted' or self.actual_mode.get('pending')):
                self.stop_haptic_prepare('Touch X activation heartbeat or Assisted mode lost')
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
        workspace=getattr(self,'completed_workspace',None)
        if (not workspace or self.lock is None or workspace['targetId']!=self.lock.id or
                abs(workspace['targetLastSeen']-self.lock.last_seen)>1e-5 or
                getattr(self,'actual_mode',{}).get('mode')!='assisted' or getattr(self,'actual_mode',{}).get('pending')):
            workspace=None
        # Preview the authoritative workspace as soon as Assisted has a locked
        # flower. Visibility never grants entry, Servo ownership or force.
        if (self.lock is not None and getattr(self,'actual_mode',{}).get('mode')=='assisted'
                and not getattr(self,'actual_mode',{}).get('pending')):
            try:
                target=self.lock.as_dict();radius=flower_radius(target)
                margin=getattr(self,'haptic_margin',.002)
                workspace={'shape':'hemisphere','center':target['position'],'normal':target['normal'],
                    'radius':radius,'flowerDiameter':target['diameter'],'visible':True,
                    'entered':bool(self.tip and entry_ready(target,self.tip.translation,margin)),
                    'entry':entry_point(target,margin),'targetId':target['id'],'targetLastSeen':target['lastSeen']}
            except (ValueError,TypeError,KeyError):workspace=None
        state = {"phase": self.phase, "reason": self.reason, "enabled": self.mode_enabled,
                 "workspace":workspace,
                 "trajectoryActive": self.owns_arm, "session": self.session, "goalId": self.goal_id,
                 "hapticPreparationSession":getattr(self,'haptic_session','') if getattr(self,'haptic_preparing',False) else '',
                 "hapticPrepared":getattr(self,'haptic_preparing',False) and self.haptic_prepared,
                 "preparationPlanning":getattr(self,'haptic_route',{}),
                 "target": self.lock.as_dict() if self.lock else None,
                 "tipFrame": self.tip_frame, "tipPosition": list(self.tip.translation) if self.tip else None,
                 "poseStamp":getattr(self,'pose_stamp',0.),
                 "toolRotation":list(self.wrist.rotation) if getattr(self,'wrist',None) else None,
                 "baseRotation":list(self.world_from_base.rotation) if getattr(self,'world_from_base',None) else None,
                 "tipReferenceFrame": self.tip_reference_frame,
                 "tipOffset": list(self.reference_from_tip.translation),
                 "distanceToFlower": self.tip_distance if self.tip_distance is not None else -1.,
                 "alignmentError": self.angle_error if self.angle_error is not None else -1.,
                 "stamp": self.get_clock().now().nanoseconds / 1e9}
        self.state_pub.publish(String(data=json.dumps(state, allow_nan=False)))


def main():
    rclpy.init()
    node = FlowerMotionController()
    # Planner state callbacks remain in their mutually-exclusive default group;
    # the TF listener's reentrant group can keep tracking fresh during planning.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.haptic_stop.set()
        node.haptic_cancel_generation.value+=1
        if node.haptic_worker is not None:node.haptic_worker.shutdown(wait=False,cancel_futures=True)
        if rclpy.ok():
            node.abort("Controller shutting down")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
