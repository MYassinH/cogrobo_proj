#!/usr/bin/env python3
"""Test virtual-robot preparation while physical Touch X activation stays off."""
import argparse
import json
import math
from pathlib import Path
import time
import uuid

import rclpy
from std_msgs.msg import String


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=float,default=180.)
    parser.add_argument('--without-device',action='store_true')
    args=parser.parse_args();root=Path(__file__).resolve().parents[1]
    rclpy.init();node=rclpy.create_node('touchx_virtual_preparation_validation')
    state={};mode={};device={};history=[];ages=[];forces=[]
    def receive(message):
        value=json.loads(message.data);state.clear();state.update(value)
        history.append({'at':time.monotonic(),'motion':value})
    def input_status(message):
        value=json.loads(message.data);device.clear();device.update(value)
        if value.get('input_age_ms') is not None:ages.append(value['input_age_ms'])
        forces.append(math.hypot(*(value.get('commanded_force_N') or [0.,0.,0.])))
    node.create_subscription(String,'/strawberry/flower_motion_state',receive,50)
    node.create_subscription(String,'/strawberry/control_mode',lambda m:mode.update(json.loads(m.data)),20)
    node.create_subscription(String,'/strawberry/touchx_status',input_status,50)
    request=node.create_publisher(String,'/strawberry/haptic_prepare_request',10)
    modes=node.create_publisher(String,'/strawberry/control_mode_request',10)
    session=uuid.uuid4().hex;report={};last=-100.
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
    try:
        deadline=time.monotonic()+120.
        while time.monotonic()<deadline:
            spin(.1)
            if mode and state.get('target') and not state.get('trajectoryActive'):
                if mode.get('mode')!='assisted' and not mode.get('pending'):modes.publish(String(data='assisted'))
                if mode.get('mode')=='assisted' and (device.get('ready') or (args.without_device and device.get('limits'))):break
        assert mode.get('mode')=='assisted' and (device.get('ready') or (args.without_device and device.get('limits'))),'Fresh Assisted tracking/settings are required'
        assert not device.get('engaged'),'Physical haptic activation must be off'
        assert not state.get('trajectoryActive'),'Another trajectory owns the arm'
        target=state['target'];margin=device['limits']['contact_margin']
        packet={'enabled':True,'session':session,'targetId':target['id'],
                'targetLastSeen':target['lastSeen'],'contactMargin':margin}
        started=time.monotonic()
        while time.monotonic()-started<args.seconds:
            if device.get('engaged'):raise RuntimeError('Physical activation detected; cancelling virtual test')
            request.publish(String(data=json.dumps(packet)));spin(.04);now=time.monotonic()
            own=state.get('hapticPreparationSession')==session
            if now-last>=5.:
                last=now;print(json.dumps({k:state.get(k) for k in ('phase','reason','tipPosition','alignmentError')}),flush=True)
            if own and (state.get('phase')=='blocked' or (state.get('hapticPrepared') and not state.get('trajectoryActive'))):break
            if now-started>4. and not own:raise RuntimeError('Preparation request not acknowledged')
        marker=(state.get('target') or {}).get('standoff');tip=state.get('tipPosition')
        report={'physical_device_required':not args.without_device,'prepared':state.get('hapticPrepared',False),'phase':state.get('phase'),'reason':state.get('reason'),
                'marker_error_m':math.dist(tip,marker) if tip and marker else None,
                'alignment_error_rad':state.get('alignmentError'),'maximum_device_input_age_ms':max(ages,default=None),
                'maximum_haptic_force_N':max(forces,default=0.),'final_motion':dict(state)}
    except Exception as error:
        report={'prepared':False,'error':str(error),'final_motion':dict(state)}
    finally:
        for _ in range(5):request.publish(String(data=json.dumps({'enabled':False,'session':session})));spin(.05)
        (root/'logs/touchx-virtual-latest.json').write_text(json.dumps(report,indent=2)+'\n')
        (root/'logs/touchx-virtual-latest-samples.jsonl').write_text('\n'.join(json.dumps(s) for s in history)+'\n')
        print('VIRTUAL_RESULT:',json.dumps(report),flush=True)
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
