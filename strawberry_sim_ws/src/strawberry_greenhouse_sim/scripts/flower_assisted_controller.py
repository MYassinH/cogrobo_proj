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
from tf2_ros import Buffer,TransformException,TransformListener

from flower_geometry import compose,inverse,rotate
from flower_transform import from_tf
from flower_assistance import AlignmentRecovery,assisted_velocity


class AssistedController(Node):
    def __init__(self):
        super().__init__('strawberry_flower_assisted_controller')
        self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self)
        self.mode={}; self.mode_at=0.; self.motion={}; self.motion_at=0.
        self.input=None; self.input_at=0.; self.scene_at=0.; self.scene_ready=False
        self.servo_status=0; self.servo_status_at=0.
        self.alignment_recovery=AlignmentRecovery()
        self.create_subscription(String,'/strawberry/control_mode',self.on_mode,10)
        self.create_subscription(String,'/strawberry/flower_motion_state',self.on_motion,10)
        self.create_subscription(String,'/strawberry/assisted_input',self.on_input,10)
        self.create_subscription(Bool,'/strawberry/flower_scene_ready',self.on_scene,10)
        self.create_subscription(Int8,'/strawberry/servo_status',self.on_servo_status,10)
        self.twist=self.create_publisher(TwistStamped,'/strawberry/assisted_twist',10)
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
        self.mode,self.mode_at=mode,time.monotonic()

    def on_motion(self,message):
        try: motion=json.loads(message.data)
        except (ValueError,TypeError): return
        if not isinstance(motion,dict): return
        old=self.motion.get('target') or {}; new=motion.get('target') or {}
        if (old.get('id'),old.get('lastSeen'))!=(new.get('id'),new.get('lastSeen')):
            self.input=None
        self.motion,self.motion_at=motion,time.monotonic()

    def on_input(self,message):
        try:
            command=json.loads(message.data)
            if type(command.get('enabled')) is not bool: return
            if command['enabled'] and not -.05 <= time.monotonic()-float(command['receivedAt']) <= .20:
                return  # A queued old command cannot acquire a fresh receipt timestamp.
            values=command['planeTarget']
            if len(values)!=3 or not all(math.isfinite(v) for v in (*values,command['advance'],command['speed'],command['targetLastSeen'])): return
            if type(command['targetId']) is not int: return
            if not -1. <= command['advance'] <= 1. or not .005 <= command['speed'] <= .15: return
            if self.mode.get('mode')!='assisted' or self.mode.get('pending'): return
        except (ValueError,KeyError,TypeError): return
        self.input,self.input_at=command,time.monotonic()

    def on_scene(self,message):
        self.scene_ready,self.scene_at=message.data,time.monotonic()

    def on_servo_status(self,message):
        self.servo_status,self.servo_status_at=message.data,time.monotonic()
        self.alignment_recovery.note_status(message.data)

    def tick(self):
        now=time.monotonic(); output=TwistStamped();output.header.frame_id='base_link'
        output.header.stamp=self.get_clock().now().to_msg()
        status={'active':False,'reason':'Select Assisted mode; enable controls with C', 'tipPosition':None}
        active=False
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
            tip=compose(wrist,from_tf(self.buffer.lookup_transform('arm_tool_link','flower_contact_tip',Time())))
            base_from_world=inverse(from_tf(self.buffer.lookup_transform('gazebo_world','base_link',Time.from_msg(wrist_tf.header.stamp))))
            status.update(tipPosition=list(tip.translation),targetId=target['id'])
            if not self.scene_ready or now-self.scene_at > 1.:
                raise ValueError('Waiting for the corrected collision scene')
            command=self.input
            if not command or now-self.input_at > .20 or not command['enabled']:
                raise ValueError('Hold left mouse to drag; Z inward / X outward')
            if command['targetId']!=target['id'] or abs(command['targetLastSeen']-target['lastSeen']) > 1e-5:
                raise ValueError('Target changed; release and re-engage controls')
            if math.dist(command['planeTarget'],tip.translation) > .5:
                raise ValueError('Cursor target is too far away; release and drag again')
            linear,angular,feedback=assisted_velocity(tip.translation,wrist.translation,wrist.rotation,
                target['position'],target['normal'],command['planeTarget'],command['advance'],command['speed'],
                alignment_enabled=self.alignment_recovery.update(True))
            linear,angular=rotate(base_from_world.rotation,linear),rotate(base_from_world.rotation,angular)
            output.twist.linear.x,output.twist.linear.y,output.twist.linear.z=linear
            output.twist.angular.x,output.twist.angular.y,output.twist.angular.z=angular
            active=True
            status.update(feedback,active=True,cursorTarget=command['planeTarget'],reason=(
                'Coarse positioning: align and centre before the final 5 cm' if not feedback['inwardAllowed'] and feedback['distance'] > .05 else
                'Final approach blocked: align and centre, or X to retreat' if not feedback['inwardAllowed'] else
                'Near flower: inward speed limited; X to retreat' if feedback['distance'] < .02 and command['advance'] > 0 else
                'Assisted: cursor plane and Z/X'))
            limits={1:'Servo slowing near singularity',2:'Servo stopped at singularity',
                    3:'Servo slowing near collision',4:'Servo stopped for collision',
                    5:'Servo stopped at joint limit',6:'Servo slowing while leaving singularity'}
            status['servoStatus']=self.servo_status
            if self.servo_status in limits and now-self.servo_status_at < 1.:
                status['reason']=limits[self.servo_status]
            if self.alignment_recovery.paused:
                status['reason']=('Joint limit: alignment paused. Drag/Z to reposition; release all input to retry'
                    if feedback['distance']>.05 else 'Joint limit: release input to retry, or use Manual for another arm posture')
            elif command['advance'] < 0:
                status['reason']='Retreat: orientation held; release X to resume alignment'
        except (ValueError,TransformException,KeyError,TypeError) as error:
            status['reason']=str(error)
        if not active:
            self.alignment_recovery.update(False)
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
