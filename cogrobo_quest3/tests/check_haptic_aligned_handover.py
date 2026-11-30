#!/usr/bin/env python3
"""Opt-in force-free software-device check against the actual aligned simulator."""
import argparse
import json
import math
from pathlib import Path
import socket
import sys
import tempfile
import threading
import time
import rclpy
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'haptic'))
from bridge import HapticBridge
from policy import cylinder_control_radius,dot
from flower_geometry import rotate


class SoftwareDevice:
    def __init__(self,adapter):
        self.engaged=False;self.button=0;self.position=[0.,0.,0.];self.latest={};self.done=threading.Event();self.seq=0
        self.client=socket.create_connection(adapter.server.getsockname());self.client.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1);self.client.settimeout(.005)
        self.client.sendall((json.dumps(dict(type='hello',session='software-handover',token=adapter.token))+'\n').encode())
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
    def run(self):
        pending=b''
        try:
            while not self.done.is_set():
                self.seq+=1
                packet=dict(type='touchx_sample',version=1,session='software-handover',seq=self.seq,
                            position_m=self.position,velocity_m_s=[0.,0.,0.],buttons=self.button,
                            engaged=self.engaged,calibrated=True,clutch_armed=True,sample_age_ms=0.,
                            commanded_force_N=[0.,0.,0.])
                self.client.sendall((json.dumps(packet)+'\n').encode())
                try:
                    data=self.client.recv(16384)
                    if not data:break
                    pending+=data
                except socket.timeout:pass
                while b'\n' in pending:
                    line,pending=pending.split(b'\n',1);self.latest=json.loads(line)
                time.sleep(.007)
        except OSError:pass
    def close(self):
        self.done.set();self.client.close();self.thread.join(timeout=1)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',action='store_true');parser.add_argument('--exercise-wall',action='store_true');args=parser.parse_args()
    if not args.run:parser.error('--run is required to simulate button input')
    rclpy.init();adapter=None;device=None;report={'physical_touchx_tested':False,'force_output':'No SDK/device opened; software samples command zero force'}
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(adapter,timeout_sec=.01)
    def wait(predicate,seconds=10.):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            spin(.03)
            if predicate():return True
        return False
    try:
        with tempfile.TemporaryDirectory(prefix='touchx-aligned-handover-') as temporary:
            adapter=HapticBridge(0,1.,.06,True,runtime=temporary,planned=True)
            device=SoftwareDevice(adapter)
            assert wait(lambda:device.latest.get('ready') and adapter.joint_model is not None and len(adapter.arm_joints)==7),'Fresh Assisted state and joint model are required'
            original=adapter.motion['tipPosition'][:]
            device.engaged=True;device.button=1;spin(.12);device.button=0
            assert wait(lambda:device.latest.get('enabled')),'Aligned handover did not enable existing Assisted control'
            assert adapter.guidance.phase=='free' and adapter.prepare_session is None,'Aligned pose unnecessarily started global preparation'
            spin(.5)
            assert device.latest.get('enabled'),'Button release cancelled the activation toggle'
            assert not adapter.motion.get('trajectoryActive'),'Aligned handover acquired a trajectory owner'
            assert abs(device.latest['geometry']['line_tolerance']-cylinder_control_radius(adapter.limits['line_tolerance']))<1e-10
            movement=math.dist(original,adapter.motion['tipPosition'])
            assert movement<.003,'Aligned handover jumped the tool'
            if args.exercise_wall:
                target=adapter.motion['target'];normal=target['normal'];maximum=0.;max_angle=0.;reached=False
                device.position=[0.,-.08,0.];end=time.monotonic()+35.
                while time.monotonic()<end:
                    spin(.04)
                    assert device.latest.get('enabled'),'Haptic control dropped during the full-speed wall test'
                    delta=[p-c for p,c in zip(adapter.motion['tipPosition'],target['position'])];axial=dot(delta,normal)
                    radial=math.hypot(*(v-axial*n for v,n in zip(delta,normal)));maximum=max(maximum,radial)
                    angle=math.degrees(math.acos(max(-1.,min(1.,-dot(rotate(adapter.motion['toolRotation'],(1.,0.,0.)),normal)))))
                    max_angle=max(max_angle,angle)
                    assert radial<=adapter.limits['line_tolerance']+1e-9,'Actual tool crossed the cylinder at full Touch X speed'
                    assert angle<3.5,'Normal orientation was lost'
                    reached=reached or radial>adapter.limits['line_tolerance']-.002
                assert reached,'Full-speed test never reached the wall region'
                device.position=[0.,0.,0.];end=time.monotonic()+30.
                while time.monotonic()<end:
                    spin(.04)
                    if math.dist(original,adapter.motion['tipPosition'])<.002:break
                return_error=math.dist(original,adapter.motion['tipPosition'])
                assert return_error<.003,'Tool did not return to the aligned start pose'
                report.update(full_speed_m_s=.06,maximum_measured_radius_m=maximum,maximum_normal_error_deg=max_angle,return_error_m=return_error)
            device.engaged=False;device.button=1
            assert wait(lambda:not device.latest.get('enabled')),'Second press did not stop input'
            report.update(passed=True,already_aligned_direct_handover=True,global_preparation_started=False,
                          activation_survived_button_release=True,toggle_off_stops=True,tool_motion_m=movement,
                          cylinder_radius_m=adapter.limits['line_tolerance'],control_radius_m=cylinder_control_radius(adapter.limits['line_tolerance']))
    except Exception as error:report.update(passed=False,error=str(error))
    finally:
        if device:device.close()
        if adapter:adapter.close();adapter.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        (ROOT/'logs/touchx-aligned-handover-check.json').write_text(json.dumps(report,indent=2)+'\n')
        print('ALIGNED_HANDOVER_RESULT:',json.dumps(report),flush=True)
    if not report.get('passed'):raise SystemExit(1)


if __name__=='__main__':main()
