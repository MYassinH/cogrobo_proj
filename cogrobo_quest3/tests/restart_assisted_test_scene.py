#!/usr/bin/env python3
"""Restart through existing launch arguments for repeatable different-plant tests."""
import argparse,json,os,subprocess,sys,time
from pathlib import Path

parser=argparse.ArgumentParser();parser.add_argument('--x',type=float,default=.1);parser.add_argument('--y',type=float,default=.75)
parser.add_argument('--yaw',type=float,default=1.5707963268);parser.add_argument('--torso',type=float,default=.25)
args=parser.parse_args();root=Path(__file__).resolve().parents[1];workspace=Path.home()/'cogrobo_proj/strawberry_sim_ws'
assert -.5<=args.y<=1. and -.5<=args.x<=6.8 and 0.<=args.torso<=.35,'Test spawn outside greenhouse aisle bounds'
subprocess.run([sys.executable,str(root/'simulation-control.py'),'stop'],cwd=root,check=True)
env=dict(os.environ,ROS_LOG_DIR=str(workspace/'run/ros_logs'),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
launch=[str(workspace/'sim.sh'),'gazebo','--headless',f'start_x:={args.x}',f'start_y:={args.y}',f'start_yaw:={args.yaw}',f'home_torso_m:={args.torso}']
with (workspace/'run/gazebo-background.log').open('ab') as log:
    child=subprocess.Popen(launch,cwd=workspace,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,env=env)
time.sleep(3.);assert child.poll() is None,'Fresh test backend did not start'
subprocess.run([sys.executable,str(root/'simulation-control.py'),'start'],cwd=root,check=True)
report={'backend_pid':child.pid,'start_x':args.x,'start_y':args.y,'start_yaw':args.yaw,'torso_m':args.torso,'launch_defaults_changed':False}
(root/'logs/assisted-test-scene.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report),flush=True)
