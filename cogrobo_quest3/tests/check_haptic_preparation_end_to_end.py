#!/usr/bin/env python3
"""Force-free software-device test of button -> production preparation -> Servo."""
import argparse,csv,json,math,sys,tempfile,time
from pathlib import Path
import rclpy
from std_msgs.msg import String,Int32
from strawberry_vision_msgs.msg import FlowerDetectionArray

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'haptic'))
from bridge import HapticBridge
from check_haptic_aligned_handover import SoftwareDevice
from flower_geometry import rotate


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',action='store_true');parser.add_argument('--vision-name',required=True)
    parser.add_argument('--report',default='haptic-preparation-end-to-end.json');args=parser.parse_args()
    if not args.run:parser.error('--run is required to move the simulated arm')
    truth=Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_flower_vision/data/flower_ground_truth_mesh.csv'
    row=next(r for r in csv.DictReader(truth.open()) if r['name']==args.vision_name)
    expected=[float(row[k]) for k in ('x','y','z')]
    rclpy.init();adapter=None;device=None
    report={'passed':False,'physical_haptic_opened':False,'force_applied':False,
            'target_source':{'kind':'vision','expected_flower_name':args.vision_name},'activations':[]}
    report_path=ROOT/'logs'/args.report
    def save():report_path.write_text(json.dumps(report,indent=2)+'\n')
    try:
        with tempfile.TemporaryDirectory(prefix='cogrobo-haptic-planner-') as runtime:
            adapter=HapticBridge(0,1.,.06,True,runtime=runtime,planned=True);device=SoftwareDevice(adapter)
            modes=adapter.create_publisher(String,'/strawberry/control_mode_request',10)
            select=adapter.create_publisher(Int32,'/flower_vision/select_id',10);visible={}
            def flowers(message):
                visible.clear()
                visible.update({f.id:[f.contact_pose.position.x,f.contact_pose.position.y,f.contact_pose.position.z] for f in message.flowers if f.hits>=5 and f.pose_quality>=.2 and f.confidence>=.5 and adapter.get_clock().now().nanoseconds/1e9-f.last_seen<.5})
            adapter.create_subscription(FlowerDetectionArray,'/flower_vision/flowers',flowers,10)
            def spin(seconds):
                end=time.monotonic()+seconds
                while time.monotonic()<end:rclpy.spin_once(adapter,timeout_sec=.005)
            def wait(predicate,seconds):
                end=time.monotonic()+seconds
                while time.monotonic()<end:
                    spin(.025)
                    if predicate():return True
                return False
            start=time.monotonic();last=-100.
            while time.monotonic()-start<180.:
                spin(.04);now=time.monotonic();target=adapter.motion.get('target')
                if now-last>1.:
                    last=now
                    if adapter.mode.get('mode')!='assisted' and not adapter.mode.get('pending'):modes.publish(String(data='assisted'))
                    if target and math.dist(target['position'],expected)>.03:
                        matches=[(math.dist(position,expected),identifier) for identifier,position in visible.items() if math.dist(position,expected)<.03]
                        if matches:select.publish(Int32(data=min(matches)[1]))
                if (target and math.dist(target['position'],expected)<.03 and adapter.joint_model is not None and
                        device.latest.get('ready') and not adapter.motion.get('trajectoryActive')):break
            else:raise RuntimeError('Fresh live flower and haptic-adapter readiness did not arrive')
            target=dict(adapter.motion['target']);report['target']=target;save()
            for index in range(3):
                device.position=[0.,0.,0.];before=adapter.motion['tipPosition'][:]
                device.engaged=True;device.button=1;spin(.12);device.button=0
                start=time.monotonic();last=-100.;saw_preparation=False
                while time.monotonic()-start<190.:
                    spin(.035);now=time.monotonic()
                    saw_preparation=saw_preparation or bool(adapter.motion.get('trajectoryActive'))
                    if now-last>5.:
                        last=now;print('HAPTIC_PREPARATION',json.dumps({'activation':index+1,'phase':adapter.motion.get('phase'),'guidance':adapter.guidance.phase,'feedback_enabled':device.latest.get('enabled'),'reason':device.latest.get('reason')}),flush=True)
                    if adapter.motion.get('phase')=='blocked':raise RuntimeError(adapter.motion.get('reason'))
                    if adapter.guidance.phase=='free' and device.latest.get('enabled'):break
                    if now-start>3. and adapter.clutch.must_release:raise RuntimeError('Adapter correctly deactivated after a readiness fault: '+str(device.latest.get('reason')))
                else:raise RuntimeError('Button activation did not complete production preparation')
                assert not adapter.motion.get('trajectoryActive') and adapter.servo,'Trajectory ownership or Servo was not released'
                assert wait(lambda:device.latest.get('enabled'),1.),'Releasing the physical button cancelled the toggle'
                tip=adapter.motion['tipPosition'];axis=rotate(adapter.motion['toolRotation'],(1.,0.,0.))
                angle=math.degrees(math.acos(max(-1.,min(1.,-sum(v*n for v,n in zip(axis,target['normal']))))))
                assert angle<3.5,'Tool was not normal at handover'
                assert device.latest.get('geometry',{}).get('hard_cylinder') is True,'Cylinder feedback geometry was not enabled'
                activation={'number':index+1,'passed':True,'preparation_executed':saw_preparation,
                    'seconds':now-start,'normal_error_deg':angle,'button_release_kept_active':True,
                    'planning':adapter.motion.get('preparationPlanning',{})}
                if index==0:
                    origin=tip[:];device.position=[.004,0.,0.]
                    assert wait(lambda:math.dist(origin,adapter.motion['tipPosition'])>.001,15.),'Stylus translation did not move the prepared tool'
                    activation['measured_stylus_motion_m']=math.dist(origin,adapter.motion['tipPosition'])
                    device.position=[0.,0.,0.];spin(1.)
                device.engaged=False;device.button=1
                assert wait(lambda:not device.latest.get('enabled'),5.),'Second press did not turn control off'
                device.button=0;spin(.4)
                activation['toggle_off_stops']=True;report['activations'].append(activation);save()
            report['passed']=True
    except BaseException as error:
        report['error']=str(error);print('HAPTIC_E2E_ERROR',str(error),flush=True)
    finally:
        if device:device.engaged=False;device.close()
        if adapter:
            adapter.close();adapter.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        save();print('HAPTIC_E2E_RESULT',json.dumps(report),flush=True)
    if not report.get('passed'):raise SystemExit(1)


if __name__=='__main__':main()
