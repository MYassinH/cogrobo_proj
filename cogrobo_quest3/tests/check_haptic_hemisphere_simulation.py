#!/usr/bin/env python3
"""Real simulated-robot entry and hemisphere checks using a force-free device."""
import argparse,json,math,os,sys,tempfile,time
from pathlib import Path
import rclpy
from std_msgs.msg import String

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'haptic'))
from bridge import HapticBridge
from check_haptic_aligned_handover import SoftwareDevice
from workspace import contains,flower_radius
from flower_geometry import rotate
from home_greenhouse import ARM_POSITIONS
from cpu_budget import reserve,restore


def main():
    p=argparse.ArgumentParser();p.add_argument('--run',action='store_true')
    p.add_argument('--report',default='hemisphere-simulation-20261123.json');a=p.parse_args()
    if not a.run:p.error('--run is required to move the simulated robot')
    rclpy.init();adapter=device=None
    report={'passed':False,'physical_hardware_tested':False,'physical_force_applied':False,
            'events':[],'motion_samples':0,'max_radius_m':0.,'min_axial_m':None}
    output=ROOT/'logs'/a.report;started=time.monotonic();status={};last_phase=None
    def save():output.write_text(json.dumps(report,indent=2)+'\n')
    def event(kind,**fields):
        item=dict(elapsed_s=round(time.monotonic()-started,3),kind=kind,**fields)
        report['events'].append(item);print('HEMISPHERE_EVENT',json.dumps(item),flush=True);save()
    def on_status(msg):status.clear();status.update(json.loads(msg.data))
    def spin(seconds=.03):
        nonlocal last_phase
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(adapter,timeout_sec=.005)
            phase=(adapter.motion.get('phase'),status.get('guidance_phase'))
            if phase!=last_phase:
                event('phase',motion=phase[0],haptic=phase[1],reason=status.get('reason'));last_phase=phase
            if device.latest.get('centering_target_m') is not None:
                goal=device.latest['centering_target_m']
                device.position=[g if abs(g-v)<.0005 else v+.30*(g-v) for v,g in zip(device.position,goal)]
    def wait(predicate,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            spin()
            if predicate():return True
        return False
    try:
        with tempfile.TemporaryDirectory(prefix='touchx-hemisphere-simulation-') as runtime:
            saved=json.loads((ROOT/'haptic/handover-position.json').read_text())
            adapter=HapticBridge(0,1.5,.06,True,runtime=runtime,planned=True,
                handover_config=saved,wall_slide=True,hemisphere=True)
            device=SoftwareDevice(adapter)
            allocation=reserve(ROOT,os.getpid())
            report['production_cpu_reservation']=bool(allocation)
            adapter.create_subscription(String,'/strawberry/touchx_status',on_status,20)
            mode=adapter.create_publisher(String,'/strawberry/control_mode_request',10)
            assert wait(lambda:adapter.motion.get('target') and adapter.servo and adapter.arm_joints and
                max(abs(q-p) for q,p in zip(adapter.arm_joints,ARM_POSITIONS))<.03,120.),'Initial home was not reached'
            report['initial_home']=dict(target=adapter.motion['target'],mode=adapter.mode)
            event('home_verified',target=adapter.motion['target']['id'])
            mode.publish(String(data='assisted'))
            assert wait(lambda:adapter.feedback and adapter.feedback.get('ready'),25.),'Assisted/haptic readiness failed: '+str(adapter.feedback)
            spin(.5);target=dict(adapter.motion['target']);radius=flower_radius(target);report['target']=target
            report['hemisphere_radius_m']=radius;report['hemisphere_diameter_m']=2*radius
            assert not status.get('workspace',{}).get('visible'),'Hemisphere visible before first successful entry'
            device.button=1;device.engaged=True;spin(.15);device.button=0
            event('button_once_released')
            began=time.monotonic();last=-100.
            while time.monotonic()-began<215.:
                spin(.04);now=time.monotonic()
                if now-last>10.:
                    last=now;print('ENTRY_PROGRESS',json.dumps({'phase':adapter.motion.get('phase'),
                        'reason':status.get('reason'),'distance':status.get('flower_distance_m')}),flush=True)
                if adapter.guidance.phase=='free' and adapter.handover.complete and device.latest.get('enabled'):break
                if adapter.motion.get('phase')=='blocked':raise RuntimeError(adapter.motion.get('reason'))
                if not device.latest.get('ready',False):raise RuntimeError('Readiness lost: '+str(device.latest.get('reason')))
                assert not (status.get('workspace') or {}).get('visible') or adapter.guidance.phase=='free','Constraint visible before measured entry'
            else:raise RuntimeError('Automatic hemisphere entry did not complete')
            tip=adapter.motion['tipPosition'];normal=target['normal'];center=target['position']
            axis=rotate(adapter.motion['toolRotation'],(1.,0.,0.))
            angle=math.degrees(math.acos(max(-1.,min(1.,-sum(x*n for x,n in zip(axis,normal))))))
            assert contains(tip,center,normal,radius,adapter.limits['contact_margin'])
            assert angle<3.5 and adapter.workspace_entered
            assert not adapter.motion.get('trajectoryActive') and adapter.servo
            report['entry']={'tip':tip,'normal_error_deg':angle,'distance_to_center_m':math.dist(tip,center),
                'preparation':adapter.motion.get('preparationPlanning'),'saved_handover_completed':adapter.handover.complete,
                'workspace':status.get('workspace')}
            event('entry_and_handover_success',radius=radius,normal_error_deg=angle)
            origin=list(device.position);first=list(tip)
            for label,delta in [('lateral',(.006,0.,0.)),('curved_wall',(.06,.03,0.)),
                                ('apex',(.0,0.,.065)),('inward',(.0,0.,-.02))]:
                device.position=[x+y for x,y in zip(origin,delta)];end=time.monotonic()+7.
                while time.monotonic()<end:
                    spin(.04)
                    current=adapter.motion['tipPosition'];d=tuple(p-c for p,c in zip(current,center))
                    axial=sum(v*n for v,n in zip(d,normal));distance=math.hypot(*d)
                    report['motion_samples']+=1;report['max_radius_m']=max(report['max_radius_m'],distance)
                    report['min_axial_m']=axial if report['min_axial_m'] is None else min(report['min_axial_m'],axial)
                    assert distance<=radius+.0005,'Measured tool escaped the hemisphere'
                    assert axial>=adapter.limits['contact_margin']-.0005,'Measured tool crossed the flower guard'
                    assert adapter.handover.complete,'Free motion restarted stylus centering'
                    assert adapter.guidance.phase=='free' and device.latest.get('ready'),'Free control was interrupted'
                event('movement_checked',direction=label,distance_m=math.dist(adapter.motion['tipPosition'],center))
            report['tool_motion_m']=math.dist(first,adapter.motion['tipPosition'])
            assert report['tool_motion_m']>.001,'Simulated end effector did not respond to stylus input'
            device.engaged=False;device.button=1
            assert wait(lambda:not device.latest.get('enabled'),3.),'Second press failed to deactivate'
            device.button=0;spin(.5)
            report['toggle_off_stops']=True;report['completed_workspace']=adapter.motion.get('workspace')
            assert report['completed_workspace'] and report['completed_workspace']['visible']
            report['passed']=True;event('all_checks_passed')
    except BaseException as error:
        report['last_status']=dict(status)
        if adapter:report['last_motion']=dict(adapter.motion)
        report['error']=str(error);event('failed',error=str(error));raise
    finally:
        if device:device.close()
        if adapter:adapter.close();adapter.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        restore(ROOT)
        report['elapsed_s']=time.monotonic()-started;save()


if __name__=='__main__':main()
