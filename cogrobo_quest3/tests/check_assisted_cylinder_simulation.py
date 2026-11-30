#!/usr/bin/env python3
"""Opt-in live simulated-robot check of the Touch X cylinder command path."""
import argparse
import json
import math
from pathlib import Path
import secrets
import socket
import sys
import time
import rclpy
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'haptic'))
sys.path.insert(0,str(Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'))
from policy import flower_axes,dot,cylinder_command,cylinder_control_radius
from flower_geometry import rotate


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',action='store_true');parser.add_argument('--restore-alignment',action='store_true');parser.add_argument('--wall-seconds',type=float,default=30.);parser.add_argument('--leave-approached',action='store_true');parser.add_argument('--direction',choices=['all','right','up','left','down'],default='all');args=parser.parse_args()
    if not args.run:parser.error('--run is required to move the simulated tool')
    rclpy.init();node=rclpy.create_node('assisted_cylinder_simulation_check')
    motion={};mode={};assistance={};history=[]
    def receive(message):
        value=json.loads(message.data);motion.clear();motion.update(value)
        if value.get('target') and value.get('tipPosition'):history.append(value)
    node.create_subscription(String,'/strawberry/flower_motion_state',receive,50)
    node.create_subscription(String,'/strawberry/control_mode',lambda m:mode.update(json.loads(m.data)),20)
    node.create_subscription(String,'/strawberry/assisted_state',lambda m:assistance.update(json.loads(m.data)),50)
    client=node.create_client(GetParameters,'/strawberry_flower_assisted_controller/get_parameters')
    output=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);session=secrets.token_hex(16);sequence=0
    target=None;report={'physical_touchx_tested':False,'steps':[]}
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
    def send(goal,advance=0.,enabled=True):
        nonlocal sequence
        sequence+=1
        packet=dict(version=1,session=session,sequence=sequence,enabled=enabled,assisted=True,
                    baseLinear=0.,baseAngular=0.,toolLinear=[0.,0.,0.],toolAngular=[0.,0.,0.],
                    planeTarget=list(goal),advance=advance,speed=.03,targetId=target['id'],targetLastSeen=target['lastSeen'],
                    alignNormal=True,mouseActive=True,cylinderConstraint=True)
        packet=cylinder_command(packet,target,radius)
        output.sendto(json.dumps(packet).encode(),('127.0.0.1',15044))
    def geometry(value):
        delta=[p-c for p,c in zip(value['tipPosition'],target['position'])];axial=dot(delta,normal)
        radius=math.hypot(*(v-axial*n for v,n in zip(delta,normal)))
        angle=math.acos(max(-1.,min(1.,-dot(rotate(value['toolRotation'],(1.,0.,0.)),normal))))
        return axial,radius,math.degrees(angle)
    try:
        deadline=time.monotonic()+15.;future=None;sent=0.;radius=None
        while time.monotonic()<deadline:
            spin(.05);now=time.monotonic()
            if future is not None:
                if future.done():
                    values=future.result().values
                    if len(values)==1 and values[0].type==3:radius=values[0].double_value
                    future=None
                elif now-sent>.5:client.remove_pending_request(future);future.cancel();future=None
            if radius is None and future is None and client.service_is_ready():
                future=client.call_async(GetParameters.Request(names=['line_tolerance']));sent=now
            if radius and motion.get('target') and mode.get('mode')=='assisted' and not motion.get('trajectoryActive'):break
        assert radius and mode.get('mode')=='assisted' and not motion.get('trajectoryActive'),'Idle Assisted mode is required'
        target=dict(motion['target']);right,up,normal=flower_axes(target['normal'])
        if args.restore_alignment:
            prior=json.loads((ROOT/'logs/assisted-align-latest.json').read_text())
            marker=prior['motion']['target']['standoff']
            desired_axial=dot([p-c for p,c in zip(marker,target['position'])],normal)
            assert .02<desired_axial<.3,'Unexpected alignment standoff'
            goal=[c+desired_axial*n for c,n in zip(target['position'],normal)]
            end=time.monotonic()+120.;last=0.
            while time.monotonic()<end:
                axial,measured,angle=geometry(motion)
                advance=max(-1.,min(1.,(axial-desired_axial)/.02))
                if advance>0. and (angle>3.5 or measured>.008):advance=0.
                send(goal,advance);spin(.04)
                if time.monotonic()-last>5.:
                    last=time.monotonic();print('RESTORE:',json.dumps(dict(axial=axial,radial=measured,angle=angle,status=assistance.get('reason'))),flush=True)
                if measured<.001 and angle<1. and abs(axial-desired_axial)<.002:break
            axial,r0,a0=geometry(motion)
            report['alignment_restored']=r0<.008 and a0<3.5 and abs(axial-desired_axial)<.003
            assert report['alignment_restored'],'Assisted Servo did not restore alignment'
        axial0,r0,a0=geometry(motion)
        if r0>=radius-.004:
            recovery_goal=[c+axial0*n for c,n in zip(target['position'],normal)];end=time.monotonic()+15.
            while time.monotonic()<end and r0>=radius-.006:
                send(recovery_goal);spin(.04);axial0,r0,a0=geometry(motion)
        assert r0<radius and a0<3.5,'Tool must be inside the cylinder and aligned first'
        report.update(radius_m=radius,control_radius_m=cylinder_control_radius(radius),initial_axial_m=axial0,initial_radial_m=r0,input_mapping='production Touch X cylinder_command')
        history.clear();wall_reached=False
        for label,direction in [('right',right),('up',up),('left',tuple(-v for v in right)),('down',tuple(-v for v in up))]:
            if args.direction!='all' and args.direction!=label:continue
            goal=[c+axial0*n+.08*d for c,n,d in zip(target['position'],normal,direction)]
            end=time.monotonic()+args.wall_seconds
            while time.monotonic()<end:
                assert mode.get('mode')=='assisted' and not mode.get('pending'),'Mode changed'
                assert motion['target']['id']==target['id'],'Target changed'
                send(goal);spin(.04)
                axial,measured,angle=geometry(motion)
                assert measured<=radius+.0001,'Actual fingertip crossed the cylinder wall'
                if measured>radius-.002:wall_reached=True
            report['steps'].append(dict(label=label,radial_m=measured,normal_error_deg=angle,controller=assistance.get('reason')))
            print('CYLINDER_STEP:',json.dumps(report['steps'][-1]),flush=True)
        assert wall_reached,'Tool did not reach a cylinder wall during the test'
        assert assistance.get('cylinderConstraint') is True,'Controller did not enforce the cylinder flag'
        # Small inward movement well clear of the flower proves axial travel is retained.
        goal=[c+(axial0-.012)*n for c,n in zip(target['position'],normal)];end=time.monotonic()+20.
        while time.monotonic()<end:
            axial,measured,angle=geometry(motion)
            send(goal,max(0.,min(.25,(axial-(axial0-.012))/.02)));spin(.04)
            if axial<axial0-.008:break
        axial,measured,angle=geometry(motion)
        assert axial<axial0-.004,'Cylinder constraint blocked axial approach'
        report['approach_distance_m']=axial0-axial
        # Restore the centreline and original standoff; leave the tool aligned.
        return_axial=axial0-.010 if args.leave_approached else axial0
        goal=[c+return_axial*n for c,n in zip(target['position'],normal)];end=time.monotonic()+30.
        while time.monotonic()<end:
            axial,measured,angle=geometry(motion);send(goal,max(-1.,min(1.,(axial-return_axial)/.02)));spin(.04)
            if measured<.002 and abs(axial-return_axial)<.002:break
        measurements=[geometry(m) for m in history]
        report.update(maximum_measured_radius_m=max(v[1] for v in measurements),
                      maximum_normal_error_deg=max(v[2] for v in measurements),final_axial_m=axial,final_radial_m=measured)
        assert report['maximum_measured_radius_m']<=radius+.0001,'Measured tool left cylinder'
        assert report['maximum_normal_error_deg']<3.5,'Normal orientation was not maintained'
        assert measured<.003 and abs(axial-return_axial)<.003,'Tool did not return to its aligned standoff'
        report['passed']=True
    except Exception as error:report.update(passed=False,error=str(error),controller=dict(assistance))
    finally:
        if target is not None:
            for _ in range(5):send(motion.get('tipPosition',target['position']),enabled=False);spin(.04)
        (ROOT/'logs/touchx-cylinder-simulation-check.json').write_text(json.dumps(report,indent=2)+'\n')
        (ROOT/'logs/touchx-cylinder-simulation-samples.jsonl').write_text('\n'.join(json.dumps(m) for m in history)+'\n')
        print('CYLINDER_RESULT:',json.dumps(report),flush=True)
        output.close();node.destroy_node();rclpy.shutdown()
    if not report.get('passed'):raise SystemExit(1)


if __name__=='__main__':main()
