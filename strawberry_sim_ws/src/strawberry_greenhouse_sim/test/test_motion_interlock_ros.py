"""Domain-91 regression: the gate independently cancels an orphaned motion goal."""

import json
import os
from pathlib import Path
import sys
import time

import pytest
import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TwistStamped
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from ee_command_gate import CommandGate

pytestmark = pytest.mark.skipif(os.environ.get("ROS_DOMAIN_ID") != "91",reason="Requires isolated ROS domain 91")


def test_mode_handoff_waits_for_owned_execution_and_does_not_replay_manual_input():
    rclpy.init();gate=CommandGate();monitor=rclpy.create_node('control_mode_handoff_check')
    executor=SingleThreadedExecutor();executor.add_node(gate);executor.add_node(monitor)
    def start(_request,response):response.success=True;return response
    server=monitor.create_service(Trigger,'/servo_node/start_servo',start)
    commands=[]
    monitor.create_subscription(TwistStamped,'/strawberry/servo_twist',commands.append,100)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:executor.spin_once(timeout_sec=.01)
    try:
        gate.servo_ready=True;spin(.2)
        owned={'trajectoryActive':True,'session':'ab'*16,'goalId':''}
        gate.on_motion_state(String(data=json.dumps(owned)))
        gate.on_mode_request(String(data='assisted'));spin(.35)
        assert gate.mode_switch.pending=='assisted' and not gate.flower_enabled
        gate.on_motion_state(String(data=json.dumps(dict(owned,trajectoryActive=False))))
        spin(.1)
        assert gate.mode_switch.mode=='assisted' and not gate.mode_switch.pending
        manual=TwistStamped();manual.header.frame_id='base_link';manual.twist.linear.x=.08
        gate.on_twist(manual);gate.on_clutch(Bool(data=True));spin(.1)
        assert not commands or commands[-1].twist.linear.x==0.
        gate.on_assisted_twist(manual);gate.on_assisted_clutch(Bool(data=True));spin(.1)
        assert commands[-1].twist.linear.x==pytest.approx(.08)
        gate.on_mode_request(String(data='manual'));spin(.4)
        assert gate.mode_switch.mode=='manual' and commands[-1].twist.linear.x==0.
        gate.on_mode_request(String(data='autonomous'));spin(.4)
        assert gate.mode_switch.mode=='autonomous' and not gate.flower_enabled
    finally:
        executor.shutdown();gate.destroy_node();monitor.destroy_node();rclpy.shutdown()


def test_public_contact_frame_matches_gripper_finger_front():
    """Check the controller's real static TF output, independently of state JSON."""
    import math
    import xml.etree.ElementTree as ET
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener
    from flower_motion_controller import FlowerMotionController
    robot = ET.parse(Path(__file__).resolve().parents[3]/'vr_preview/robot_description.urdf').getroot()
    origin = robot.find("joint[@name='gripper_grasping_frame_joint']/origin")
    roll,pitch,yaw = (float(v)/2 for v in origin.get('rpy').split())
    cr,sr,cp,sp,cy,sy = math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch),math.cos(yaw),math.sin(yaw)
    rclpy.init()
    controller = FlowerMotionController()
    monitor = rclpy.create_node('contact_tip_tf_monitor')
    executor = SingleThreadedExecutor()
    executor.add_node(controller); executor.add_node(monitor)
    buffer = Buffer(); listener = TransformListener(buffer,monitor)
    publisher = StaticTransformBroadcaster(monitor)
    tf = TransformStamped()
    tf.header.frame_id,tf.child_frame_id = 'gripper_link','gripper_grasping_frame'
    tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z = map(float,origin.get('xyz').split())
    tf.transform.rotation.x,tf.transform.rotation.y,tf.transform.rotation.z,tf.transform.rotation.w = (
        sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy,cr*cp*cy+sr*sp*sy)
    publisher.sendTransform(tf)
    try:
        end = time.monotonic()+5
        while time.monotonic()<end and not buffer.can_transform('gripper_link','flower_contact_tip',Time()):
            executor.spin_once(timeout_sec=.05)
        contact = buffer.lookup_transform('gripper_link','flower_contact_tip',Time()).transform.translation
        assert math.dist((contact.x,contact.y,contact.z),(0.,0.,-.22875)) < 1e-6
        assert not controller.running and not controller.owns_arm
    finally:
        executor.remove_node(controller); executor.remove_node(monitor)
        controller.destroy_node(); monitor.destroy_node()
        executor.shutdown(); rclpy.shutdown()


def test_orphaned_goal_is_stopped_without_unlocking_manual_input():
    rclpy.init()
    gate = CommandGate()
    monitor = rclpy.create_node("motion_interlock_test_monitor")
    executor = SingleThreadedExecutor()
    executor.add_node(gate)
    executor.add_node(monitor)
    cancelled, stops, acks, commands = [], [], [], []
    def cancel(request,response):
        cancelled.append(list(request.goal_info.goal_id.uuid))
        response.return_code = CancelGoal.Response.ERROR_NONE
        return response
    def start(_request,response):
        response.success = True
        return response
    monitor.create_service(CancelGoal,"/execute_trajectory/_action/cancel_goal",cancel)
    monitor.create_service(Trigger,"/servo_node/start_servo",start)
    monitor.create_subscription(String,"/trajectory_execution_event",lambda m:stops.append(m.data),10)
    monitor.create_subscription(String,"/strawberry/flower_interlock_ack",lambda m:acks.append(m.data),10)
    monitor.create_subscription(TwistStamped,"/strawberry/servo_twist",commands.append,100)
    heartbeat = monitor.create_publisher(String,"/strawberry/flower_motion_state",10)
    twist_pub = monitor.create_publisher(TwistStamped,"/strawberry/hand_twist",10)
    clutch_pub = monitor.create_publisher(Bool,"/strawberry/hand_clutch",10)
    session, goal = "ab"*16, "cd"*16
    def spin(seconds):
        until=time.monotonic()+seconds
        while time.monotonic()<until:
            executor.spin_once(timeout_sec=.01)
    try:
        spin(.5)
        gate.servo_ready = True
        message=String(data=json.dumps({"trajectoryActive":True,"session":session,"goalId":goal}))
        for _ in range(4):
            heartbeat.publish(message)
            spin(.1)
        assert session+":"+goal in acks
        command=TwistStamped()
        command.header.frame_id="base_link"
        command.twist.linear.z=.05
        twist_pub.publish(command)
        clutch_pub.publish(Bool(data=True))
        spin(.1)
        assert commands and all(abs(m.twist.linear.z)<1e-9 for m in commands)
        spin(1.)  # The controller stops heartbeating, without publishing a release.
        assert list(bytes.fromhex(goal)) in cancelled
        assert "stop" in stops
        assert gate.trajectory_active
        # A restarted controller's unrelated session cannot release the old goal.
        heartbeat.publish(String(data=json.dumps({"trajectoryActive":False,"session":"ef"*16,"goalId":""})))
        spin(.1)
        assert gate.trajectory_active
    finally:
        executor.shutdown()
        gate.destroy_node()
        monitor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_atomic_joint_commands_are_exclusive_expire_and_obey_ownership():
    from control_msgs.msg import JointJog
    rclpy.init();gate=CommandGate();monitor=rclpy.create_node('atomic_assisted_gate_check')
    executor=SingleThreadedExecutor();executor.add_node(gate);executor.add_node(monitor)
    def start(_request,response):response.success=True;return response
    monitor.create_service(Trigger,'/servo_node/start_servo',start)
    joint=[];twists=[]
    monitor.create_subscription(JointJog,'/strawberry/servo_joint_jog',joint.append,100)
    monitor.create_subscription(TwistStamped,'/strawberry/servo_twist',twists.append,100)
    pub=monitor.create_publisher(String,'/strawberry/assisted_command',10)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:executor.spin_once(timeout_sec=.005)
    def send(kind='joint',received=None):
        now=time.monotonic();values=[.08]*7 if kind=='joint' else [.03,0.,0.,0.,0.,0.]
        pub.publish(String(data=json.dumps(dict(kind=kind,values=values,enabled=True,
                    receivedAt=now if received is None else received,generatedAt=now))))
    try:
        gate.servo_ready=True;gate.mode_switch.mode='assisted';spin(.2)
        for _ in range(6):send();spin(.05)
        assert joint and joint[-1].velocities==pytest.approx([.08]*7)
        assert all(m.twist.linear.x==0. for m in twists)
        for _ in range(5):send('twist');spin(.05)
        assert list(joint[-1].velocities)==[0.]*7 and twists[-1].twist.linear.x==pytest.approx(.03)
        send(received=time.monotonic()-1.);spin(.3)
        assert list(joint[-1].velocities)==[0.]*7 and twists[-1].twist.linear.x==0.
        gate.on_motion_state(String(data=json.dumps({'trajectoryActive':True,'session':'cd'*16,'goalId':''})))
        for _ in range(4):send();spin(.05)
        assert list(joint[-1].velocities)==[0.]*7 and twists[-1].twist.linear.x==0.
        gate.on_motion_state(String(data=json.dumps({'trajectoryActive':False,'session':'cd'*16,'goalId':''})))
        gate.on_mode_request(String(data='manual'));spin(.35)
        assert list(joint[-1].velocities)==[0.]*7
    finally:
        executor.shutdown();gate.destroy_node();monitor.destroy_node();rclpy.shutdown()
