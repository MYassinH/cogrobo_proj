#!/usr/bin/env python3
"""Optional Touch X input/feedback adapter; existing simulation nodes are unchanged."""
import argparse
from collections import deque
import hmac
import json
import math
import os
from pathlib import Path
import secrets
import signal
import socket
import sys
import threading
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import Bool, Int8, String
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

from policy import Clutch, GuidanceStage, vector, flower_axes, dot, cylinder_command, cylinder_control_radius
from handover import FixedHandover
from wall_slide import CylinderWallSlide
from workspace import flower_radius,entry_ready,entry_point,command_inside
from speed_follow import OperatorSpeed

sys.path.insert(0,str(Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'))
from flower_geometry import rotate
from flower_posture import ArmPosture
from robot_view import RobotView

ROOT = Path(__file__).resolve().parents[1]
LIMITS = ('line_tolerance', 'resistance_scale', 'resistance_distance', 'contact_margin')


class HapticBridge(Node):
    def __init__(self, port, scale, speed, align, command_port=15044, runtime=None, planned=False,handover_config=None,wall_slide=False,hemisphere=False,movement_frame='flower',camera_mount=None,speed_follow=False,axis_signs=(1.,1.,1.)):
        super().__init__('touchx_assisted_adapter', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.clutch = Clutch(scale, speed)
        self.speed_follow=OperatorSpeed(speed_follow and hemisphere)
        if len(axis_signs)!=3 or any(type(s) not in (int,float) or s not in (-1.,1.) for s in axis_signs):
            raise ValueError('Each device direction must be +1 or -1')
        self.axis_signs=tuple(axis_signs)
        self.guidance = GuidanceStage()
        self.handover = FixedHandover(handover_config)
        self.hemisphere=hemisphere;self.workspace_entered=False;self.workspace_target=None
        if movement_frame not in ('flower','robot-view'):raise ValueError('Invalid device movement frame')
        self.movement_frame=movement_frame;self.camera_model=None;self.camera_error=None
        self.camera_positions={};self.camera_joints_at=-100.
        if movement_frame=='robot-view':
            visual_path=Path.home()/'cogrobo_proj/strawberry_sim_ws/vr_preview/Assets/Resources/tiago_visuals.json'
            self.camera_mount=camera_mount if camera_mount is not None else json.loads(visual_path.read_text())['camera']
        self.wall_slide = CylinderWallSlide(wall_slide,hemisphere=hemisphere)
        self.align = align
        self.planned=planned
        self.prepare_session=None
        self.prepare_started=0.
        self.prepare_pub=self.create_publisher(String,'/strawberry/haptic_prepare_request',10)
        self.auto_alignment = False
        self.command_port = command_port
        self.runtime = Path(runtime) if runtime is not None else ROOT/'logs'
        self.runtime.mkdir(parents=True,exist_ok=True)
        self.lock = threading.RLock()
        self.stopping = threading.Event()
        self.sample = None
        self.sample_at = -100.
        self.connection = None
        self.feedback = None
        self.feedback_at = -100.
        self.feedback_seq = 0
        self.transport = {'feedback_packets':0,'max_feedback_gap_s':0.,
                          'max_feedback_queue_age_s':0.}
        self.mode = {}; self.mode_at = -100.
        self.motion = {}; self.motion_at = -100.
        self.assistance = {}; self.assistance_at = -100.
        self.scene = self.servo = False
        self.scene_at = self.servo_at = -100.
        self.servo_status = 0; self.servo_status_at = -100.
        self.limits = None; self.limits_at = -100.; self.parameter_future = None; self.parameter_started = 0.
        self.joint_model=None;self.arm_joints=();self.arm_joints_at=-100.
        self.submitted = None; self.submitted_at = -100.
        self.command_history = deque(maxlen=16)
        self.observed = None; self.observed_at = -100.
        self.sent_enabled = False
        self.command_sequence = 0; self.command_session = secrets.token_hex(16)
        self.output = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.buffer = None if planned else Buffer()
        self.listener = None if planned else TransformListener(self.buffer, self)
        self.parameters = self.create_client(GetParameters, '/strawberry_flower_assisted_controller/get_parameters')
        self.status = self.create_publisher(String, '/strawberry/touchx_status', 10)
        for topic, name in [('/strawberry/control_mode','mode'), ('/strawberry/flower_motion_state','motion'),
                            ('/strawberry/assisted_state','assistance'), ('/strawberry/assisted_input','observed')]:
            self.create_subscription(String, topic, lambda msg, name=name:self.on_json(name,msg), 10)
        self.create_subscription(Bool, '/strawberry/flower_scene_ready', lambda m:self.on_bool('scene',m), 10)
        self.create_subscription(Bool, '/strawberry/servo_ready', lambda m:self.on_bool('servo',m), 10)
        self.create_subscription(Int8, '/strawberry/servo_status', self.on_servo_status, 10)
        self.create_subscription(String,'/robot_description',self.on_joint_model,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState,'/joint_states',self.on_arm_joints,10)
        self.create_timer(.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(1., self.query_limits, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.last_log = -100.
        # Internal rolling restart: preserve an already-open native calibration
        # session. Normal launches always generate a fresh authentication token.
        resumed=os.environ.pop('TOUCHX_RESUME_TOKEN',None)
        if resumed is not None and (len(resumed)!=64 or any(c not in '0123456789abcdef' for c in resumed)):
            raise ValueError('Invalid session-resumption token')
        self.token = resumed or secrets.token_hex(32)
        self.server = socket.create_server(('127.0.0.1', port), backlog=1)
        self.server.settimeout(.5)
        config = self.runtime/'touchx-assisted-connection.json'
        config.write_text(json.dumps({'host':'127.0.0.1','port':self.server.getsockname()[1],'token':self.token}))
        config.chmod(0o600)
        self.worker = threading.Thread(target=self.serve, daemon=True); self.worker.start()

    def on_json(self, name, message):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict): return
            setattr(self, name, value); setattr(self, name+'_at', time.monotonic())
        except (ValueError, TypeError): pass

    def on_bool(self, name, message):
        setattr(self, name, message.data); setattr(self, name+'_at', time.monotonic())

    def on_servo_status(self, message):
        self.servo_status = message.data; self.servo_status_at = time.monotonic()

    def on_joint_model(self,message):
        try:self.joint_model=ArmPosture(message.data)
        except Exception:self.joint_model=None
        self.arm_joints_at=-100.
        if self.movement_frame=='robot-view':
            try:self.camera_model=RobotView(message.data,self.camera_mount);self.camera_error=None
            except Exception as error:self.camera_model=None;self.camera_error=str(error)
            self.camera_positions={};self.camera_joints_at=-100.

    def on_arm_joints(self,message):
        values=dict(zip(message.name,message.position))
        if self.camera_model is not None:
            names=self.camera_model.joint_names
            if all(name in values and math.isfinite(values[name]) for name in names):
                self.camera_positions={name:values[name] for name in names};self.camera_joints_at=time.monotonic()
        if self.joint_model is None:return
        try:positions=tuple(values[name] for name in self.joint_model.names)
        except KeyError:return
        if all(math.isfinite(v) for v in positions):
            self.arm_joints=positions;self.arm_joints_at=time.monotonic()

    def device_axes(self,target,base_rotation,now):
        # Hold one image-aligned frame for the activation. Releasing/re-enabling
        # after a head or base move captures the new view without a goal jump.
        if self.movement_frame=='flower':
            axes=flower_axes(target['normal'],rotate(base_rotation,(0.,0.,1.)))
        else:
            if self.clutch.anchor is not None:return self.clutch.anchor[2]
            if self.camera_model is None:raise ValueError('Waiting for robot camera geometry: '+str(self.camera_error or 'robot model'))
            if now-self.camera_joints_at>.2:raise ValueError('Waiting for fresh robot camera joints')
            axes=self.camera_model.axes(self.camera_positions,base_rotation)
        return tuple(tuple(sign*v for v in axis) for sign,axis in zip(getattr(self,'axis_signs',(1.,1.,1.)),axes))

    def aligned_handover_ready(self,target,tip,error,now):
        if getattr(self,'hemisphere',False) and not entry_ready(target,tip,self.limits['contact_margin']):return False
        model=getattr(self,'joint_model',None)
        if model is None:return False
        if (now-self.arm_joints_at>.2 or len(self.arm_joints)!=len(model.names)
                or not all(lo<=q<=hi for q,lo,hi in zip(self.arm_joints,model.lower,model.upper))):return False
        if (not self.servo or now-self.servo_at>.4 or now-self.mode_at>.5
                or self.mode.get('mode')!='assisted' or self.mode.get('pending')
                or self.motion.get('trajectoryActive') or not 0.<=error<=.04):return False
        normal=flower_axes(target['normal'])[2]
        delta=tuple(p-c for p,c in zip(tip,target['position']));axial=dot(delta,normal)
        return math.hypot(*(v-axial*n for v,n in zip(delta,normal)))<=.005

    def query_limits(self):
        now=time.monotonic()
        if self.parameter_future is not None and not self.parameter_future.done():
            if now-self.parameter_started <= .5: return
            expired,self.parameter_future=self.parameter_future,None
            self.parameters.remove_pending_request(expired)
            expired.cancel()
        if not self.parameters.service_is_ready(): return
        request = GetParameters.Request(); request.names = list(LIMITS)
        self.parameter_future = self.parameters.call_async(request)
        self.parameter_started=now
        def done(future):
            if future is not self.parameter_future: return
            try:
                values = future.result().values
                if len(values) != len(LIMITS): return
                numbers = [v.double_value for v in values]
                if not all(v.type == 3 for v in values) or not all(math.isfinite(v) and v > 0 for v in numbers): return
                self.limits = dict(zip(LIMITS,numbers)); self.limits_at = time.monotonic()
            except (AttributeError, TypeError): pass
        self.parameter_future.add_done_callback(done)

    def send_input(self, values, enabled):
        self.command_sequence += 1
        packet = {'version':1,'session':self.command_session,'sequence':self.command_sequence,
                  'enabled':enabled,'assisted':True,'baseLinear':0.,'baseAngular':0.,
                  'toolLinear':[0.,0.,0.],'toolAngular':[0.,0.,0.],
                  'alignNormal':self.align,'mouseActive':enabled, **values}
        self.output.sendto(json.dumps(packet).encode(), ('127.0.0.1',self.command_port))
        if enabled:self.command_history.append((time.monotonic(),dict(values)))
        self.sent_enabled = enabled

    def stop_input(self):
        if self.sent_enabled and self.submitted:
            self.send_input(self.submitted, False)
        self.submitted = None
        self.command_history.clear()

    def cancel_preparation(self):
        if self.prepare_session:
            self.prepare_pub.publish(String(data=json.dumps({'enabled':False,'session':self.prepare_session})))
            self.prepare_session=None
        self.guidance.reset()

    def prepare(self,target,tip,alignment_error,now):
        if not self.prepare_session and HapticBridge.aligned_handover_ready(self,target,tip,alignment_error,now):
            self.guidance.phase='free'
            return True
        if not self.prepare_session:
            self.prepare_session=secrets.token_hex(16);self.prepare_started=now
        self.prepare_pub.publish(String(data=json.dumps({'enabled':True,'session':self.prepare_session,
            'targetId':target['id'],'targetLastSeen':target['lastSeen'],
            'contactMargin':self.limits['contact_margin'],'hemisphereConstraint':getattr(self,'hemisphere',False)})))
        if self.motion.get('hapticPreparationSession')!=self.prepare_session:
            if now-self.prepare_started>2.:raise ValueError('Haptic preparation controller did not acknowledge activation')
            return False
        if self.motion.get('phase')=='blocked':raise ValueError(self.motion.get('reason','Preparation blocked'))
        self.guidance.phase='aligning' if 'align' in self.motion.get('phase','') else 'positioning'
        if self.motion.get('hapticPrepared'):
            self.guidance.phase='aligning'
            marker=target['standoff']
            if (not self.motion.get('trajectoryActive') and self.servo and now-self.servo_at<=.4
                    and alignment_error<=.06 and math.dist(tip,marker)<=.008 and
                    (not getattr(self,'hemisphere',False) or entry_ready(target,tip,self.limits['contact_margin']))):
                self.guidance.phase='free'
                return True
        return False

    def owns_input(self, now):
        command = self.observed
        if not command or now-self.observed_at > .15 or not command.get('enabled'): return False
        try:
            # The unchanged gateway runs at 20 Hz, while the device adapter runs
            # at 50 Hz. Acknowledge an exact recently sent command, rather than
            # comparing an older accepted command to the newest moving target.
            return any(now-at<.20 and command['targetId']==sent['targetId'] and
                    command.get('cylinderConstraint',False)==sent.get('cylinderConstraint',False) and
                    command.get('hemisphereConstraint',False)==sent.get('hemisphereConstraint',False) and
                    abs(command['targetLastSeen']-sent['targetLastSeen'])<1e-6 and
                    abs(command['speed']-sent['speed'])<1e-8 and
                    command.get('feedForwardVelocity')==sent.get('feedForwardVelocity') and
                    abs(command['advance']-sent['advance'])<1e-8 and
                    math.dist(command['planeTarget'],sent['planeTarget'])<1e-8
                    for at,sent in self.command_history)
        except (KeyError, TypeError): return False

    def tick(self):
        now = time.monotonic(); ready = active = preparing = centering = False; reason = 'Waiting for simulation'
        self.speed_follow.observe_clock(now,self.get_clock().now().nanoseconds/1e9)
        axial = lateral = None
        alignment_error = None
        marker_error = None
        workspace=None;owns_preparation=False;axes=None
        with self.lock:
            sample, sample_at, session = self.sample, self.sample_at, self.connection
        target = self.motion.get('target')
        try:
            if now-self.mode_at > .5 or self.mode.get('mode') != 'assisted' or self.mode.get('pending') or self.mode.get('automaticEnabled'):
                self.guidance.reset()
                raise ValueError('Select Assisted mode on the PC')
            owns_preparation=bool(self.prepare_session and self.motion.get('hapticPreparationSession')==self.prepare_session)
            if now-self.motion_at>.5:raise ValueError('Waiting for fresh robot motion status')
            if self.motion.get('trajectoryActive') and not owns_preparation:
                raise ValueError('Arm trajectory does not belong to this Touch X session')
            if not target or not target.get('locked'):
                raise ValueError('Select a reliable flower and wait for autonomous motion to stop')
            if not self.scene or now-self.scene_at > 1.: raise ValueError('Waiting for the existing collision scene')
            if (not self.servo or now-self.servo_at > .4) and not (self.planned and self.prepare_session): raise ValueError('Waiting for the existing Servo gate')
            if self.limits is None or now-self.limits_at > 3.: raise ValueError('Waiting for Assisted movement settings')
            if self.hemisphere:
                self.limits['hemisphere_radius']=flower_radius(target)
                key=(target['id'],target['lastSeen'])
                if key!=self.workspace_target:self.workspace_entered=False;self.workspace_target=key
            if sample is None or now-sample_at > .10: raise ValueError('Waiting for fresh Touch X input')
            if self.planned:
                # The existing planner already validates these transforms at
                # 20 Hz. Reuse its timestamped pose instead of decoding the
                # entire robot TF stream again in this optional adapter.
                stamp=float(self.motion.get('poseStamp',0.))
                if stamp<=0 or not -.1<=self.get_clock().now().nanoseconds/1e9-stamp<=.5:
                    raise ValueError('Robot transforms are stale')
                tip=vector(self.motion['tipPosition'])
                rotation=vector(self.motion['baseRotation'],size=4,bound=1.001)
                wrist_rotation=vector(self.motion['toolRotation'],size=4,bound=1.001)
            else:
                wrist = self.buffer.lookup_transform('gazebo_world','arm_tool_link',Time())
                tip_tf = self.buffer.lookup_transform('gazebo_world','flower_contact_tip',Time())
                base = self.buffer.lookup_transform('gazebo_world','base_link',Time())
                for transform in (wrist,tip_tf,base):
                    stamp = transform.header.stamp.sec+transform.header.stamp.nanosec/1e9
                    if not -.1 <= self.get_clock().now().nanoseconds/1e9-stamp <= .5:
                        raise ValueError('Robot transforms are stale')
                p = tip_tf.transform.translation; tip = (p.x,p.y,p.z)
                q = base.transform.rotation; rotation = (q.x,q.y,q.z,q.w)
                q = wrist.transform.rotation; wrist_rotation=(q.x,q.y,q.z,q.w)
            if target.get('standoff'):marker_error=math.dist(tip,vector(target['standoff']))
            axes = self.device_axes(target,rotation,now)
            normal=target['normal'];delta=tuple(a-b for a,b in zip(tip,target['position']))
            axial=dot(delta,normal)
            lateral=math.sqrt(sum((v-axial*n)**2 for v,n in zip(delta,normal)))
            pointing=rotate(wrist_rotation,(1.,0.,0.))
            alignment_error=math.acos(max(-1.,min(1.,-dot(pointing,normal))))
            ready = True
            if self.planned and self.prepare_session and self.guidance.phase!='free':self.clutch.rebase(sample,tip,axes)
            command = self.clutch.step(sample,ready and sample['clutch_armed'],target,tip,axes)
            if command is None:
                self.speed_follow.reset()
                self.guidance.interrupt()
                self.handover.reset()
                self.wall_slide.reset()
            elif not self.planned:
                handed_over=self.guidance.observe(target,tip,self.limits['line_tolerance'],now,
                                                 alignment_error if self.align else 0.)
                if handed_over:
                    self.clutch.rebase(sample,tip,axes)
                    command=self.clutch.step(sample,ready,target,tip,axes)
            if not sample['calibrated']: reason = 'Calibrate Touch X: move through its comfortable range'
            elif self.clutch.must_release: reason = 'Release, then press the stylus button to activate'
            elif command is None: reason = 'Press the stylus button once to activate; press again to deactivate'
            else:
                owned = self.owns_input(now)
                preparing=False
                if self.planned:
                    if self.guidance.phase=='free':
                        if self.prepare_session:
                            self.prepare_pub.publish(String(data=json.dumps({'enabled':True,'session':self.prepare_session,
                                'targetId':target['id'],'targetLastSeen':target['lastSeen'],
                                'contactMargin':self.limits['contact_margin'],'hemisphereConstraint':self.hemisphere})))
                    elif self.prepare(target,tip,alignment_error,now):
                        self.clutch.rebase(sample,tip,axes)
                        command=self.clutch.step(sample,True,target,tip,axes)
                    else:preparing=True
                if not preparing and self.guidance.phase=='free':
                    if not self.handover.observe(sample['position_m'],sample['velocity_m_s'],now):
                        centering=True
                        self.clutch.rebase(sample,tip,axes)
                    elif self.handover.just_completed:
                        self.clutch.rebase(sample,tip,axes)
                        command=self.clutch.step(sample,True,target,tip,axes)
                command=self.guidance.acquisition_command(command,tip,target)
                if self.guidance.phase=='free' and not centering:
                    retreat_axis=[dot(axis,target['normal']) for axis in self.clutch.anchor[2]]
                    command=self.wall_slide.apply(command,sample,tip,target,self.limits,alignment_error,retreat_axis=retreat_axis)
                    if self.wall_slide.active or self.wall_slide.just_stopped:
                        self.clutch.shift_robot_axial(self.wall_slide.axial_progress,normal)
                    if self.wall_slide.just_stopped:
                        if self.wall_slide.stop_kind=='release':
                            self.clutch.rebase_lateral(sample,tip,axes,normal)
                        else:self.clutch.rebase(sample,tip,axes)
                        command=self.clutch.step(sample,True,target,tip,axes)
                if self.guidance.phase=='free':
                    command=(command_inside(command,target,self.limits['contact_margin'],tip) if self.hemisphere else
                             cylinder_command(command,target,self.limits['line_tolerance']))
                if self.guidance.phase=='free' and lateral<=self.limits['line_tolerance'] and 0<=axial<=2*self.limits['resistance_distance']+self.limits['contact_margin']:
                    self.auto_alignment=True
                elif lateral>2*self.limits['line_tolerance']:
                    self.auto_alignment=False
                command['alignNormal']=(self.align or self.auto_alignment) and self.guidance.phase!='positioning'
                command['postureOnly']=self.align and self.guidance.phase=='positioning'
                # Match the original B-only gesture: no cursor drag while the
                # posture controller holds the tip and acquires orientation.
                command['mouseActive']=self.guidance.phase!='aligning'
                if preparing:
                    self.speed_follow.reset()
                    self.stop_input()
                    active=owns_preparation and self.motion.get('phase')!='blocked'
                    reason=self.motion.get('reason','Planning marker positioning and normal alignment')
                elif centering:
                    self.speed_follow.reset()
                    # The robot remains at its measured normal pose while the
                    # native servo guides only the stylus to the saved point.
                    self.stop_input()
                    active=now-self.assistance_at<.15 and not self.assistance.get('active',False)
                    reason='Centering Touch X at the saved handover position; robot held still'
                else:
                    if self.speed_follow.enabled and not self.wall_slide.active:
                        command['feedForwardVelocity']=self.speed_follow.velocity(sample,self.clutch.anchor[2],self.clutch.scale,now,self.clutch.speed)
                    else:self.speed_follow.reset()
                    self.send_input(command,True)
                    self.submitted, self.submitted_at = command, now
                    active = (owned and now-self.assistance_at < .15 and self.assistance.get('active') is True and
                              self.assistance.get('targetId') == target['id'])
                if active and not preparing and not centering:
                    reason={'positioning':'Positioning tool on the blue normal marker',
                            'aligning':'Using original Assisted alignment at the blue marker',
                            'free':('Translation inside flower hemisphere; tool held normal' if self.hemisphere else
                                    'Translation inside flower-normal cylinder; tool held normal')}[self.guidance.phase]
                    if self.wall_slide.active:reason=self.wall_slide.reason
                elif not preparing and not centering:reason='Waiting for the existing Assisted input gate; release PC mouse/keys'
            geometry = self.clutch.geometry(target,tip,self.limits) if self.clutch.anchor else None
            if geometry is not None:
                geometry['hard_cylinder']=self.guidance.phase=='free' and not self.hemisphere
                if geometry['hard_cylinder']:
                    geometry['line_tolerance']=cylinder_control_radius(self.limits['line_tolerance'])/self.clutch.scale
            if self.hemisphere:
                if preparing:self.workspace_entered=False
                if self.guidance.phase=='free' and entry_ready(target,tip,self.limits['contact_margin']):self.workspace_entered=True
                workspace={'shape':'hemisphere','center':target['position'],'normal':target['normal'],
                    'radius':flower_radius(target),'flowerDiameter':target['diameter'],
                    'entry':entry_point(target,self.limits['contact_margin']),
                    'visible':True,'entered':self.workspace_entered,'targetId':target['id'],'targetLastSeen':target['lastSeen']}
        except Exception as error:
            # A failed TF/service/protocol check must never leave force armed.
            ready = active = False; reason = str(error); geometry = None
            self.clutch.reset()
            self.guidance.interrupt()
            self.handover.reset()
            self.wall_slide.reset()
            self.speed_follow.reset()
            self.workspace_entered=False
        if not self.clutch.anchor or not ready:
            self.stop_input()
            self.cancel_preparation()
            self.auto_alignment=False
        self.feedback_seq += 1
        collision_stop = now-self.servo_status_at < .5 and self.servo_status in (2,4,5)
        feedback = {'type':'touchx_feedback','version':1,'session':session,'seq':self.feedback_seq,
                    'sample_seq':sample['seq'] if sample else 0,'ready':ready,
                    'enabled':active and (not self.planned or self.guidance.phase=='free'),
                    'preparing':bool(self.planned and preparing and ready),
                    'centering_target_m':list(self.handover.position) if centering and ready else None,
                    'wall_sliding':bool(self.wall_slide.active and active and not centering),
                    'geometry':geometry,'collision_stop':collision_stop,
                    'guide_to_normal':False,'reason':reason}
        with self.lock:
            self.feedback = feedback
            self.feedback_at = time.monotonic()
        status = {'ready':ready,'active':active,'reason':reason,'calibrated':sample.get('calibrated') if sample else False,
                  'movement_frame':self.movement_frame,'movement_axes_world':self.clutch.anchor[2] if self.clutch.anchor else axes,
                  'device_axis_signs':list(self.axis_signs),
                  'device_anchor_m':list(self.clutch.anchor[0]) if self.clutch.anchor else None,
                  'tool_anchor_world_m':list(self.clutch.anchor[1]) if self.clutch.anchor else None,
                  'speed_following':self.speed_follow.enabled,'simulation_rate':self.speed_follow.simulation_rate,
                  'device_velocity_m_s':sample.get('velocity_m_s') if sample else None,
                  'feed_forward_velocity_m_s':self.submitted.get('feedForwardVelocity') if self.submitted else None,
                  'robot_camera_link':self.camera_model.link if self.camera_model is not None else None,
                  'workspace':workspace if ready else None,
                  'motion_age_ms':1000*(now-self.motion_at),'mode_age_ms':1000*(now-self.mode_at),
                  'owns_preparation':owns_preparation,'motion_preparation_session':self.motion.get('hapticPreparationSession'),
                  'motion_scale':self.clutch.scale,'maximum_speed_m_s':self.clutch.speed,
                  'native_maximum_force_N':sample.get('maximum_force_N') if sample else None,
                  'native_continuous_force_rating_N':sample.get('continuous_force_rating_N') if sample else None,
                  'button':bool(sample and sample['buttons']&1),'limits':self.limits,
                  'engaged':sample.get('engaged',False) if sample else False,
                  'calibration_code':sample.get('calibration_code') if sample else None,
                  'calibration_styles':sample.get('calibration_styles') if sample else None,
                  'calibration_driver_bits':sample.get('calibration_driver_bits') if sample else None,
                  'calibration_driver_result':sample.get('calibration_driver_result') if sample else None,
                  'native_readiness_trip':{key:sample.get('readiness_trip_'+key) for key in
                      ('count','mask','feedback_age_ms','feedback_seq','reason')} if sample else None,
                  'client_clutch_armed':sample.get('clutch_armed') if sample else False,
                  'auto_normal_alignment':self.auto_alignment,
                  'guidance_phase':'centering' if centering else self.guidance.phase,
                  'handover_position_m':self.handover.position,
                  'handover_complete':self.handover.complete,
                  'handover_error_m':self.handover.error,
                  'wall_sliding':self.wall_slide.active,
                  'wall_slide_requested_radius_m':self.wall_slide.radius,
                  'wall_slide_reason':self.wall_slide.reason,
                  'requested_target_m':self.submitted.get('planeTarget') if self.submitted else None,
                  'requested_advance':self.submitted.get('advance') if self.submitted else None,
                  'planned_preparation':self.planned,'preparation_session':self.prepare_session,
                  'normal_alignment_requested':self.align and self.guidance.phase!='positioning' and not centering,
                  'controller_reason':self.assistance.get('reason'),
                  'normal_alignment_error_deg':math.degrees(alignment_error) if alignment_error is not None else None,
                  'normal_error_m':lateral,'flower_distance_m':axial,
                  'cylinder_constraint':self.guidance.phase=='free' and not centering and not self.hemisphere,
                  'hemisphere_constraint':self.guidance.phase=='free' and not centering and self.hemisphere,
                  'cylinder_radius_m':self.limits['line_tolerance'] if self.limits else None,
                  'cylinder_control_radius_m':cylinder_control_radius(self.limits['line_tolerance']) if self.limits else None,
                  'marker_error_m':marker_error,
                  'input_age_ms':max(0.,(now-sample_at)*1000.) if sample else None,
                  'device_sample_seq':sample.get('seq') if sample else None,
                  'collision_scene_ready':self.scene,
                  'collision_scene_age_ms':max(0.,(now-self.scene_at)*1000.),
                  'position_m':sample.get('position_m') if sample else None,
                  'commanded_force_N':sample.get('commanded_force_N') if sample else None,
                  'transport':dict(self.transport)}
        self.status.publish(String(data=json.dumps(status,allow_nan=False)))
        if now-self.last_log > 1.:
            self.last_log = now
            (self.runtime/'touchx-assisted-status.json').write_text(json.dumps(status,indent=2)+'\n')
            print('TOUCHX_STATUS:',json.dumps(status,allow_nan=False),flush=True)

    def serve(self):
        while not self.stopping.is_set():
            try: client, _ = self.server.accept()
            except socket.timeout: continue
            except OSError: break
            session = None
            try:
                # Feedback must not wait for the next device sample or a 50 ms
                # receive timeout. Keep the unchanged 100 ms native force lease
                # and give new descriptors a short, independent polling bound.
                client.settimeout(.005); client.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
                pending = b''; sequence = -1; last_feedback = -1; accepted = time.monotonic()
                last_sent = None
                while not self.stopping.is_set():
                    try:
                        chunk = client.recv(8192)
                        if not chunk: break
                        pending += chunk
                    except socket.timeout: pass
                    if len(pending) > 16384: raise ValueError('Packet too large')
                    if session is None and time.monotonic()-accepted > 3: break
                    while b'\n' in pending:
                        line,pending = pending.split(b'\n',1); packet = json.loads(line)
                        if session is None:
                            if packet.get('type') != 'hello' or not hmac.compare_digest(str(packet.get('token','')),self.token):
                                raise ValueError('Pairing rejected')
                            session = packet.get('session')
                            if not isinstance(session,str) or not 1 <= len(session) <= 64: raise ValueError('Invalid session')
                            with self.lock:
                                self.connection = session; self.sample = None; self.sample_at = -100.
                            continue
                        if packet.get('session') != session or packet.get('type') != 'touchx_sample': raise ValueError('Invalid session packet')
                        if type(packet.get('seq')) is not int or packet['seq'] <= sequence: continue
                        vector(packet.get('position_m'),bound=2.); vector(packet.get('velocity_m_s'),bound=10.)
                        measured_force=vector(packet.get('commanded_force_N'),bound=1.750001)
                        if math.hypot(*measured_force)>1.750001:raise ValueError('Force telemetry exceeds the native continuous cap')
                        if 'engaged' in packet and type(packet['engaged']) is not bool:raise ValueError('Invalid toggle state')
                        if type(packet.get('calibrated')) is not bool or type(packet.get('clutch_armed')) is not bool or type(packet.get('buttons')) is not int or not 0 <= packet['buttons'] <= 15:
                            raise ValueError('Invalid device flags')
                        age=packet.get('sample_age_ms',0.)
                        if type(age) not in (int,float) or not math.isfinite(age) or not 0.<=age<=100.:
                            raise ValueError('Stale device sample')
                        sequence = packet['seq']
                        with self.lock: self.sample = packet; self.sample_at = time.monotonic()-age/1000.
                    with self.lock:
                        feedback = self.feedback
                        generated_at = self.feedback_at
                    if session and feedback and feedback['session'] == session and feedback['seq'] != last_feedback:
                        client.settimeout(.1)
                        client.sendall((json.dumps(feedback,allow_nan=False)+'\n').encode())
                        sent = time.monotonic()
                        self.transport['feedback_packets'] += 1
                        self.transport['max_feedback_queue_age_s'] = max(
                            self.transport['max_feedback_queue_age_s'],sent-generated_at)
                        if last_sent is not None:
                            self.transport['max_feedback_gap_s'] = max(
                                self.transport['max_feedback_gap_s'],sent-last_sent)
                        last_sent = sent
                        client.settimeout(.005); last_feedback = feedback['seq']
            except (OSError,ValueError,TypeError) as error:
                print('TOUCHX_CONNECTION:',type(error).__name__,flush=True)
            finally:
                client.close()
                with self.lock: self.connection = None; self.sample = None; self.sample_at = -100.

    def close(self):
        self.stopping.set(); self.cancel_preparation(); self.stop_input(); self.server.close(); self.output.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=15120)
    parser.add_argument('--scale',type=float,default=.5)
    parser.add_argument('--speed',type=float,default=3.0)
    parser.add_argument('--align-normal',action='store_true',default=True)
    parser.add_argument('--command-port',type=int,default=15044)
    parser.add_argument('--wall-slide',action=argparse.BooleanOptionalAction,default=True)
    parser.add_argument('--hemisphere',action=argparse.BooleanOptionalAction,default=True)
    parser.add_argument('--movement-frame',choices=('robot-view','flower'),default='robot-view')
    parser.add_argument('--follow-speed',action=argparse.BooleanOptionalAction,default=True)
    parser.add_argument('--axis-signs',nargs=3,type=float,choices=(-1.,1.),default=(1.,1.,1.))
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    handover_path=ROOT/'haptic/handover-position.json'
    handover_config=json.loads(handover_path.read_text()) if handover_path.exists() else None
    effective_speed=args.speed if args.hemisphere else min(args.speed,.06)
    node = HapticBridge(args.port,args.scale,effective_speed,args.align_normal,args.command_port,planned=True,
                        handover_config=handover_config,wall_slide=args.wall_slide,hemisphere=args.hemisphere,
                        movement_frame=args.movement_frame,speed_follow=args.follow_speed,axis_signs=args.axis_signs)
    def stop(*_): raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop); signal.signal(signal.SIGINT,stop)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
