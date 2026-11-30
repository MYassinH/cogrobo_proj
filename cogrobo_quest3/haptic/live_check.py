#!/usr/bin/env python3
"""Observe a real Touch X button test; never synthesize device activation."""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from std_msgs.msg import String


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=float,default=600.)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[1]
    rclpy.init();node=rclpy.create_node('touchx_live_validation')
    state={};motion={};mode={};samples=[]
    def receive(message):
        value=json.loads(message.data);state.clear();state.update(value)
        samples.append({'at':time.monotonic(),'status':value,'motion':dict(motion)})
    node.create_subscription(String,'/strawberry/touchx_status',receive,100)
    node.create_subscription(String,'/strawberry/flower_motion_state',lambda m:motion.update(json.loads(m.data)),20)
    node.create_subscription(String,'/strawberry/control_mode',lambda m:mode.update(json.loads(m.data)),20)
    request=node.create_publisher(String,'/strawberry/control_mode_request',10)
    began=time.monotonic();last=-100.;selected=False;seen_free=False;off_at=None
    try:
        while time.monotonic()-began<args.seconds:
            rclpy.spin_once(node,timeout_sec=.05);now=time.monotonic()
            if not selected and mode and motion.get('target') and not motion.get('trajectoryActive'):
                if mode.get('mode')=='assisted' and not mode.get('pending'):selected=True
                elif not mode.get('pending'):request.publish(String(data='assisted'))
            if state.get('guidance_phase')=='free' and state.get('active'):seen_free=True
            if seen_free and state.get('engaged') is False and off_at is None:off_at=now
            if off_at is not None and now-off_at>1.:break
            if now-last>=5.:
                last=now
                print(json.dumps({k:state.get(k) for k in ('calibrated','ready','engaged','button','active',
                    'guidance_phase','marker_error_m','normal_alignment_error_deg','reason')}),flush=True)
    finally:
        free=[x for x in samples if x['status'].get('guidance_phase')=='free' and x['status'].get('active')]
        points=[x['motion'].get('tipPosition') for x in free if x['motion'].get('tipPosition')]
        movement=max((math.dist(a,b) for a in points[::max(1,len(points)//100)] for b in points[::max(1,len(points)//100)]),default=0.)
        forces=lambda rows:max((math.hypot(*(x['status'].get('commanded_force_N') or [0.,0.,0.])) for x in rows),default=0.)
        inactive=[x for x in samples if x['status'].get('engaged') is False]
        faults=[x['status']['reason'] for x in samples if x['status'].get('engaged') and not x['status'].get('ready')]
        report={'samples':len(samples),'reached_free_control':bool(free),'toggle_off_after_free':off_at is not None,
            'activation_persisted_after_button_release':any(x['status'].get('engaged') and not x['status'].get('button') for x in samples),
            'free_tip_movement_m':movement,'maximum_force_N':forces(samples),'maximum_inactive_force_N':forces(inactive),
            'first_free_marker_error_m':free[0]['status'].get('marker_error_m') if free else None,
            'maximum_free_normal_error_deg':max((x['status']['normal_alignment_error_deg'] for x in free if x['status'].get('normal_alignment_error_deg') is not None),default=None),
            'faults':list(dict.fromkeys(faults)),'final_status':dict(state),'final_motion':dict(motion)}
        report['normal_held']=bool(free) and report['maximum_free_normal_error_deg'] is not None and report['maximum_free_normal_error_deg']<=math.degrees(.06)+.001
        report['physical_stop_press_observed']=off_at is not None and any(abs(x['at']-off_at)<.3 and x['status'].get('button') for x in samples)
        report['passed']=(bool(free) and report['physical_stop_press_observed'] and movement>.01
                          and forces(samples)<=.800001 and forces(inactive)<=1e-6 and report['normal_held'] and not faults)
        (root/'logs/touchx-latest-live.json').write_text(json.dumps(report,indent=2)+'\n')
        (root/'logs/touchx-latest-live-samples.jsonl').write_text('\n'.join(json.dumps(x) for x in samples)+'\n')
        print('LIVE_RESULT:',json.dumps(report),flush=True)
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
