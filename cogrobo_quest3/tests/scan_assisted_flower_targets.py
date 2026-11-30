#!/usr/bin/env python3
"""Aim the existing simulated head controller to inspect other live flowers."""
import argparse,json,sys,time
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from std_msgs.msg import String,Bool
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from strawberry_vision_msgs.msg import FlowerDetectionArray
from action_msgs.msg import GoalStatus

parser=argparse.ArgumentParser();parser.add_argument('--run',action='store_true');parser.add_argument('--pan',type=float,default=.12);parser.add_argument('--tilt',type=float,default=-.98);args=parser.parse_args()
if not args.run:parser.error('--run is required to move the simulated head')
if not -.9<=args.pan<=.9 or not -1.15<=args.tilt<=.4:parser.error('Requested inspection pose outside conservative head bounds')
rclpy.init(args=['--ros-args','-p','use_sim_time:=true']);node=rclpy.create_node('inspect_other_assisted_flower_targets')
mode={};motion={};flowers={};all_flowers={};servo={}
node.create_subscription(String,'/strawberry/control_mode',lambda m:mode.update(json.loads(m.data)),10)
node.create_subscription(String,'/strawberry/flower_motion_state',lambda m:motion.update(json.loads(m.data)),10)
node.create_subscription(Bool,'/strawberry/servo_ready',lambda m:servo.update(ready=m.data),10)
def observed(message):
    flowers.clear()
    for f in message.flowers:
        if f.stage!='open' or f.hits<5 or f.pose_quality<.2 or f.confidence<.5:continue
        if node.get_clock().now().nanoseconds/1e9-f.last_seen>.5:continue
        value={'id':f.id,'position':[f.contact_pose.position.x,f.contact_pose.position.y,f.contact_pose.position.z],
               'normal':[-f.approach_direction.x,-f.approach_direction.y,-f.approach_direction.z],
               'quality':f.pose_quality,'confidence':f.confidence,'last_seen':f.last_seen,'hits':f.hits}
        flowers[f.id]=value;all_flowers[f.id]=value
node.create_subscription(FlowerDetectionArray,'/flower_vision/flowers',observed,10)
publisher=node.create_publisher(String,'/strawberry/control_mode_request',10)
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
spin(3.);assert motion and not motion.get('trajectoryActive'),'Arm must be idle before inspecting other targets'
old_mode=mode.get('mode');end=time.monotonic()+15.;last=-100.
while time.monotonic()<end:
    if mode.get('mode')=='manual' and not mode.get('pending') and servo.get('ready'):break
    if time.monotonic()-last>1.:publisher.publish(String(data='manual'));last=time.monotonic()
    spin(.05)
else:raise RuntimeError('Manual camera inspection did not become ready')
client=ActionClient(node,FollowJointTrajectory,'/head_controller/follow_joint_trajectory');assert client.wait_for_server(timeout_sec=10.)
goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=['head_1_joint','head_2_joint']
goal.trajectory.points=[JointTrajectoryPoint(positions=[args.pan,args.tilt])];goal.trajectory.points[0].time_from_start.sec=2
future=client.send_goal_async(goal);rclpy.spin_until_future_complete(node,future,timeout_sec=10.)
assert future.done() and future.result().accepted,'Head inspection goal rejected'
result=future.result().get_result_async();rclpy.spin_until_future_complete(node,result,timeout_sec=20.)
assert result.done() and result.result().status==GoalStatus.STATUS_SUCCEEDED,'Head inspection pose not reached'
spin(8.)
if old_mode=='assisted':
    publisher.publish(String(data='assisted'));spin(1.)
report={'pan':args.pan,'tilt':args.tilt,'live_flowers':list(flowers.values()),'observed_flowers':list(all_flowers.values()),'mode':mode}
root=Path(__file__).resolve().parents[1];(root/'logs/assisted-other-flower-scan.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2));node.destroy_node();rclpy.shutdown()
