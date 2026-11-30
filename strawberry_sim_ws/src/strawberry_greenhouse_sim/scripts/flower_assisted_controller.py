#!/usr/bin/env python3
"""Mouse-plane and Z/X shared control through the existing Servo command gate."""

import json
import math
import time

import rclpy
from rclpy.clock import Clock,ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool,Int8,String
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetStateValidity
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from tf2_ros import Buffer,TransformException,TransformListener

from flower_geometry import compose,inverse,rotate
from flower_transform import from_tf
from flower_assistance import AlignmentRecovery,CursorPID,assisted_velocity,cross
from flower_posture import ArmPosture
from flower_redundancy import solve_posture,limit_approved_velocity
from flower_workspace import flower_radius


class AssistedController(Node):
    def __init__(self):
        super().__init__('strawberry_flower_assisted_controller')
        self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self)
        self.mode={}; self.mode_at=0.; self.motion={}; self.motion_at=0.
        self.input=None; self.input_at=0.; self.scene_at=0.; self.scene_ready=False
        self.servo_status=0; self.servo_status_at=0.
        self.alignment_recovery=AlignmentRecovery()
        self.pid=CursorPID()
        self.arm_model=None; self.joints={}; self.joints_at=0.
        self.posture_pending=None; self.posture_approved=None; self.posture_requested_at=-1.
        self.last_joint_velocity=[0.]*7; self.tip_hold=None
        self.posture_report={}
        self.validity=self.create_client(GetStateValidity,'/check_state_validity')
        self.create_subscription(String,'/robot_description',self.on_description,
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState,'/joint_states',self.on_joints,qos_profile_sensor_data)
        self.last_tip=None; self.last_tip_stamp=None; self.tip_velocity=(0.,0.,0.)
        self.settings={}
        for name,default in [('line_tolerance',.025),('resistance_scale',.010),
                             ('resistance_distance',.05),('contact_margin',.002)]:
            self.settings[name]=float(self.declare_parameter(name,default).value)
            if not math.isfinite(self.settings[name]) or self.settings[name]<=0.:
                raise ValueError(name+' must be finite and positive')
        self.create_subscription(String,'/strawberry/control_mode',self.on_mode,10)
        self.create_subscription(String,'/strawberry/flower_motion_state',self.on_motion,10)
        self.create_subscription(String,'/strawberry/assisted_input',self.on_input,10)
        self.create_subscription(Bool,'/strawberry/flower_scene_ready',self.on_scene,10)
        self.create_subscription(Int8,'/strawberry/servo_status',self.on_servo_status,10)
        self.twist=self.create_publisher(TwistStamped,'/strawberry/assisted_twist',10)
        self.command_output=self.create_publisher(String,'/strawberry/assisted_command',10)
        self.clutch=self.create_publisher(Bool,'/strawberry/assisted_clutch',10)
        self.status=self.create_publisher(String,'/strawberry/assisted_state',10)
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_mode(self,message):
        try: mode=json.loads(message.data)
        except (ValueError,TypeError): return
        if not isinstance(mode,dict): return
        if mode.get('mode')!='assisted' or mode.get('pending'):
            self.input=None
            self.alignment_recovery.update(False)
            self.pid.reset()
            self.reset_posture()
        self.mode,self.mode_at=mode,time.monotonic()

    def on_motion(self,message):
        try: motion=json.loads(message.data)
        except (ValueError,TypeError): return
        if not isinstance(motion,dict): return
        old=self.motion.get('target') or {}; new=motion.get('target') or {}
        if (old.get('id'),old.get('lastSeen'))!=(new.get('id'),new.get('lastSeen')):
            self.input=None
            self.alignment_recovery.update(False)
            self.pid.reset()
            self.reset_posture()
        self.motion,self.motion_at=motion,time.monotonic()

    def on_input(self,message):
        try:
            command=json.loads(message.data)
            if type(command.get('enabled')) is not bool: return
            for key,default in [('alignNormal',False),('mouseActive',True),('postureOnly',False),('cylinderConstraint',False),('hemisphereConstraint',False)]:
                if type(command.get(key,default)) is not bool: return
                command.setdefault(key,default)
            if command['hemisphereConstraint'] and command['cylinderConstraint']:return
            if command['enabled'] and not -.05 <= time.monotonic()-float(command['receivedAt']) <= .20:
                return  # A queued old command cannot acquire a fresh receipt timestamp.
            values=command['planeTarget']
            if len(values)!=3 or not all(math.isfinite(v) for v in (*values,command['advance'],command['speed'],command['targetLastSeen'])): return
            if type(command['targetId']) is not int: return
            if not -1. <= command['advance'] <= 1. or not .005 <= command['speed'] <= (3.0 if command['hemisphereConstraint'] else .15): return
            feed_forward=command.get('feedForwardVelocity')
            if feed_forward is not None:
                if not command['hemisphereConstraint'] or not isinstance(feed_forward,list) or len(feed_forward)!=3:return
                if not all(type(v) in (int,float) and math.isfinite(v) for v in feed_forward):return
                if math.hypot(*feed_forward)>3.000000001:return
            if self.mode.get('mode')!='assisted' or self.mode.get('pending'): return
        except (ValueError,KeyError,TypeError): return
        # Keep the original bridge receipt time: a delayed/repeated packet must
        # not gain a second 0.20 s lease when it reaches this subscription.
        self.input=command
        self.input_at=float(command['receivedAt']) if command['enabled'] else time.monotonic()

    def on_scene(self,message):
        self.scene_ready,self.scene_at=message.data,time.monotonic()

    def on_description(self,message):
        try:self.arm_model=ArmPosture(message.data)
        except (ValueError,KeyError,TypeError) as error:
            self.get_logger().warn('Posture model unavailable: '+str(error))
            self.arm_model=None
        self.reset_posture()

    def on_joints(self,message):
        if all(math.isfinite(v) for v in message.position):
            self.joints=dict(zip(message.name,message.position));self.joints_at=time.monotonic()

    def reset_posture(self):
        if self.posture_pending:
            for future in self.posture_pending['futures']:future.cancel()
        self.posture_pending=self.posture_approved=None
        self.posture_requested_at=-1.;self.last_joint_velocity=[0.]*7;self.tip_hold=None
        self.posture_report={}

    def posture_joints(self,linear,angular,wrist,tip,tip_offset,target,now,command):
        """Continuously optimise the five-dimensional task and validate short paths."""
        import numpy as np
        zero=[0.]*7
        self.posture_report={'postureActive':False,'postureStatus':'Waiting for a fresh arm model'}
        model=self.arm_model
        if model is None or now-self.joints_at>.20:return zero
        try:
            q=np.asarray([self.joints[name] for name in model.names]);T,_=model.pose(self.joints)
        except (ValueError,KeyError):return zero
        if (math.dist(T[:3,3],wrist.translation)>.003 or
                sum(a*b for a,b in zip(T[:3,0],rotate(wrist.rotation,(1.,0.,0.))))<.999):return zero
        offset=np.asarray(tip.translation)-np.asarray(wrist.translation)
        velocity=np.asarray(linear)+np.cross(angular,offset)
        # Acquiring a large initial tilt must not consume all movement freedom.
        # Small pointing corrections retain full gain, so an aligned tool stays
        # aligned while the null-space controller rearranges the joints.
        clearance=max(0.,float(np.min(model.margins(q))))
        acquisition=min(1.,max(0.,(np.linalg.norm(angular)-.08)/.12))
        alignment_gain=1.-acquisition+acquisition*min(1.,clearance/.06)**2
        angular=tuple(alignment_gain*np.asarray(angular))
        moving=command['mouseActive'] or abs(command['advance'])>0.
        if moving or self.tip_hold is None:self.tip_hold=np.asarray(tip.translation)
        else:
            # Correct integration/smoothing drift while the joints rearrange.
            velocity=3.*(self.tip_hold-np.asarray(tip.translation))
            velocity*=min(1.,.005/max(np.linalg.norm(velocity),1e-12))
        normal=np.asarray(target['normalBase']);center=np.asarray(target['centerBase'])
        distance=float((np.asarray(tip.translation)-center)@normal)
        inward=float(velocity@normal)
        boundary=2.*max(0.,distance-self.settings['contact_margin'])
        if inward < -boundary:velocity+=normal*(-boundary-inward)
        line=center+normal*distance
        toward=line-np.asarray(tip.translation)
        if np.linalg.norm(toward)<=self.settings['line_tolerance']:
            toward=center-np.asarray(tip.translation)
        directions=(toward,-normal,velocity)
        # Velocity-following changes advance every device sample. Reuse only
        # the already collision-approved joint ray for the same gesture; the
        # limiter below still checks every new direction, speed and boundary.
        advance_gesture=('velocity-follow' if command.get('feedForwardVelocity') is not None else command['advance'])
        token=(target['id'],target['lastSeen']);gesture=(command['mouseActive'],advance_gesture,command.get('cylinderConstraint',False),command.get('hemisphereConstraint',False))
        def matches(proposal):
            return (proposal['target']==token and proposal['gesture']==gesture and now-proposal['at']<=.15 and
                    max(abs(q-proposal['q']))<=.035)
        pending=self.posture_pending
        if pending and (not matches(pending) or all(f.done() for f in pending['futures'])):
            if matches(pending) and all(f.done() and not f.cancelled() for f in pending['futures']):
                try:valid=all(f.result() is not None and f.result().valid for f in pending['futures'])
                except Exception:valid=False
                if valid:self.posture_approved=dict(pending,at=now)
            for future in pending['futures']:
                if not future.done():future.cancel()
            self.posture_pending=None
        approved=self.posture_approved
        if approved and not matches(approved):self.posture_approved=None;approved=None
        if now-self.posture_requested_at>=.045 and self.posture_pending is None and self.validity.service_is_ready():
            self.posture_requested_at=now
            solution=solve_posture(model,self.joints,tip_offset,velocity,angular,directions,
                                   previous=self.last_joint_velocity,
                                   max_joint_speed=2.35 if command.get('hemisphereConstraint',False) else .35,
                                   joint_speed_scale=1. if command.get('hemisphereConstraint',False) else .3,
                                   max_angular_speed=2. if command.get('hemisphereConstraint',False) else .2,
                                   plane=(normal,center,self.settings['contact_margin']),
                                   cylinder=(normal,center,self.settings['line_tolerance']) if command.get('cylinderConstraint',False) else None,
                                   hemisphere=(normal,center,flower_radius(target),self.settings['contact_margin']) if command.get('hemisphereConstraint',False) else None)
            if solution is not None:
                futures=[]
                for step in solution.path:
                    state=dict(self.joints);state.update(zip(model.names,step))
                    request=GetStateValidity.Request();request.group_name='arm'
                    request.robot_state.joint_state.name=list(state)
                    request.robot_state.joint_state.position=[float(v) for v in state.values()]
                    futures.append(self.validity.call_async(request))
                self.posture_pending={'target':token,'gesture':gesture,'at':now,'q':q.copy(),
                    'velocity':velocity.copy(),'omega':np.asarray(angular),'solution':solution,'futures':futures}
        if approved:
            solution=approved['solution']
            dq,applied_scale=limit_approved_velocity(model,self.joints,tip_offset,solution.velocities,
                velocity,angular,normal,center,self.settings['line_tolerance'],self.settings['contact_margin'],
                cylinder_radius=self.settings['line_tolerance'] if command.get('cylinderConstraint',False) else None,
                hemisphere_radius=flower_radius(target) if command.get('hemisphereConstraint',False) else None)
            self.last_joint_velocity=dq.tolist()
            self.posture_report={'postureActive':True,'postureStatus':'Continuous shoulder/elbow/wrist optimisation',
                'postureTaskScale':solution.scale,'postureNullSpeed':solution.null_speed,
                'postureJointMargin':solution.margin,'postureTaskCondition':solution.condition,
                'postureAlignmentGain':alignment_gain,'postureAppliedScale':applied_scale,
                'postureApprovalAge':now-approved['at']}
            if solution.condition>17. and solution.scale<.95:
                self.posture_report['postureStatus']='Continuous posture: slowing near a task singularity'
            elif solution.scale<.95:
                self.posture_report['postureStatus']='Continuous posture: speed limited by joint clearance'
            return dq.tolist()
        self.last_joint_velocity=zero
        self.posture_report={'postureActive':False,'postureStatus':'Checking continuous joint motion'}
        return zero

    def on_servo_status(self,message):
        self.servo_status,self.servo_status_at=message.data,time.monotonic()

    def tick(self):
        now=time.monotonic(); output=TwistStamped();output.header.frame_id='base_link'
        output.header.stamp=self.get_clock().now().to_msg()
        status={'active':False,'reason':'Select Assisted mode; enable controls with C', 'tipPosition':None,
                'lineTolerance':self.settings.get('line_tolerance',.025)}
        active=False;joint_values=None;received_at=now
        try:
            if now-self.mode_at > .6 or self.mode.get('mode')!='assisted' or self.mode.get('pending'):
                raise ValueError('Assisted mode is not active')
            target=self.motion.get('target')
            if now-self.motion_at > .5 or not target or not target.get('locked'):
                raise ValueError('Select a reliable flower first')
            if self.motion.get('trajectoryActive'):
                raise ValueError('Waiting for autonomous motion to stop')
            # Use the published, measured contact frame. A missing/stale TF stops input.
            wrist_tf=self.buffer.lookup_transform('gazebo_world','arm_tool_link',Time())
            age=(self.get_clock().now().nanoseconds-Time.from_msg(wrist_tf.header.stamp).nanoseconds)/1e9
            if not -.1 <= age <= .5: raise ValueError('Robot transform is stale')
            wrist=from_tf(wrist_tf)
            wrist_from_tip=from_tf(self.buffer.lookup_transform('arm_tool_link','flower_contact_tip',Time()))
            tip=compose(wrist,wrist_from_tip)
            stamp=Time.from_msg(wrist_tf.header.stamp).nanoseconds/1e9
            dt=.05
            if self.last_tip_stamp is not None and stamp>self.last_tip_stamp:
                dt=stamp-self.last_tip_stamp
                if dt<=.5:
                    blend=1.-math.exp(-dt/.10)
                    velocity=tuple((a-b)/dt for a,b in zip(tip.translation,self.last_tip))
                    self.tip_velocity=tuple(v+blend*(u-v) for v,u in zip(self.tip_velocity,velocity))
                else:
                    self.tip_velocity=(0.,0.,0.); self.pid.reset()
            elif self.last_tip_stamp is not None and stamp<self.last_tip_stamp:
                self.tip_velocity=(0.,0.,0.); self.pid.reset()
            self.last_tip=tip.translation; self.last_tip_stamp=stamp
            base_from_world=inverse(from_tf(self.buffer.lookup_transform('gazebo_world','base_link',Time.from_msg(wrist_tf.header.stamp))))
            n=target['normal']; s=sum((a-b)*v for a,b,v in zip(tip.translation,target['position'],n))
            status.update(tipPosition=list(tip.translation),targetId=target['id'],
                          linePoint=[c+s*v for c,v in zip(target['position'],n)])
            if not self.scene_ready or now-self.scene_at > 1.:
                raise ValueError('Waiting for the corrected collision scene')
            command=self.input
            if not command or now-self.input_at > .20 or not command['enabled']:
                raise ValueError('Drag sideways; Z inward / X outward; B toggles alignment')
            if command['targetId']!=target['id'] or abs(command['targetLastSeen']-target['lastSeen']) > 1e-5:
                raise ValueError('Target changed; release and re-engage controls')
            if command['mouseActive'] and math.dist(command['planeTarget'],tip.translation) > .5:
                raise ValueError('Cursor target is too far away; release and drag again')
            linear,angular,feedback=assisted_velocity(tip.translation,wrist.translation,wrist.rotation,
                target['position'],target['normal'],command['planeTarget'],command['advance'],command['speed'],
                alignment_enabled=command['alignNormal'],cylinder_constraint=command.get('cylinderConstraint',False),
                hemisphere_radius=flower_radius(target) if command.get('hemisphereConstraint',False) else None,
                response_scale=20. if command.get('hemisphereConstraint',False) else 1.,
                feed_forward_velocity=command.get('feedForwardVelocity'),
                mouse_active=command['mouseActive'],pid=self.pid,measured_velocity=self.tip_velocity,
                dt=dt,latency=.20+max(0.,age),**self.settings)
            linear,angular=rotate(base_from_world.rotation,linear),rotate(base_from_world.rotation,angular)
            received_at=command['receivedAt']
            # Optional Touch X positioning reuses the same collision-approved
            # posture solver with zero pointing rate, before normal alignment.
            if command['alignNormal'] or command['postureOnly']:
                local_target=dict(target,centerBase=compose(base_from_world,
                    type(tip)(tuple(target['position']),(0.,0.,0.,1.))).translation,
                    normalBase=rotate(base_from_world.rotation,target['normal']))
                joint_values=self.posture_joints(linear,angular,compose(base_from_world,wrist),
                    compose(base_from_world,tip),wrist_from_tip.translation,local_target,now,command)
            else:self.reset_posture()
            output.twist.linear.x,output.twist.linear.y,output.twist.linear.z=linear
            output.twist.angular.x,output.twist.angular.y,output.twist.angular.z=angular
            active=True
            status.update(feedback,active=True,cursorTarget=command['planeTarget'],
                alignmentEnabled=command['alignNormal'],reason=(
                'Flower plane: inward motion blocked; X retreats' if not feedback['inwardAllowed'] and command['advance']>0 else
                'Near flower: inward resistance increasing; X retreats' if feedback['approachGain']<1. and command['advance']>0 else
                'Assisted: drag sideways; Z inward / X outward; B alignment'))
            status.update(self.posture_report)
            if (command['alignNormal'] or command['postureOnly']) and status['reason'].startswith('Assisted:'):
                status['reason']=self.posture_report.get('postureStatus','Continuous normal alignment')
            limits={1:'Servo slowing near singularity',2:'Servo stopped at singularity',
                    3:'Servo slowing near collision',4:'Servo stopped for collision',
                    5:'Servo stopped at joint limit',6:'Servo slowing while leaving singularity'}
            status['servoStatus']=self.servo_status
            if self.servo_status in limits and now-self.servo_status_at < 1.:
                status['reason']=limits[self.servo_status]
        except (ValueError,TransformException,KeyError,TypeError) as error:
            status['reason']=str(error)
        if not active:
            self.alignment_recovery.update(False)
            self.pid.reset()
            self.reset_posture()
        if not active:
            kind='stop';values=[]
        elif joint_values is not None:
            kind='joint';values=joint_values
        else:
            kind='twist';values=[output.twist.linear.x,output.twist.linear.y,output.twist.linear.z,
                                output.twist.angular.x,output.twist.angular.y,output.twist.angular.z]
        self.command_output.publish(String(data=json.dumps({'kind':kind,'values':values,'enabled':active,
                                    'hemisphereConstraint':bool(active and command.get('hemisphereConstraint',False)),
                                    'receivedAt':received_at,'generatedAt':now})))
        self.twist.publish(output); self.clutch.publish(Bool(data=active))
        self.status.publish(String(data=json.dumps(status,allow_nan=False)))


def main():
    rclpy.init();node=AssistedController()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if rclpy.ok():node.clutch.publish(Bool(data=False))
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
