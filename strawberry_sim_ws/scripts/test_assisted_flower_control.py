#!/usr/bin/env python3
"""Domain-93 full automatic + UDP-driven assisted control, with independent finger TF."""
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import uuid

ROOT=Path(__file__).resolve().parents[1]


def check_assistance():
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from std_msgs.msg import Int8,String
    from sensor_msgs.msg import JointState
    from rclpy.qos import qos_profile_sensor_data
    from tf2_ros import Buffer,TransformListener
    sys.path.insert(0,str(ROOT/'src/strawberry_greenhouse_sim/scripts'))
    from flower_geometry import rotate
    from flower_assistance import dot
    rclpy.init();node=rclpy.create_node('assisted_motion_fixture',parameter_overrides=[Parameter('use_sim_time',value=True)])
    buffer=Buffer();listener=TransformListener(buffer,node);state={};samples=[];atomic=[]
    node.create_subscription(String,'/strawberry/control_mode',lambda m:state.update(mode=json.loads(m.data)),10)
    node.create_subscription(String,'/strawberry/flower_motion_state',lambda m:state.update(motion=json.loads(m.data)),10)
    node.create_subscription(String,'/strawberry/assisted_state',lambda m:state.update(assist=json.loads(m.data)),10)
    node.create_subscription(String,'/strawberry/assisted_command',lambda m:atomic.append((time.monotonic(),json.loads(m.data))),100)
    node.create_subscription(Int8,'/strawberry/servo_status',lambda m:state.update(servo_status=m.data),10)
    node.create_subscription(JointState,'/joint_states',lambda m:state.update(joints=dict(zip(m.name,m.position))),qos_profile_sensor_data)
    output=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);session=uuid.uuid4().hex;sequence=0
    def wait(predicate,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            if predicate():return True
        return False
    def send(**values):
        nonlocal sequence
        sequence+=1
        packet=dict(version=1,session=session,sequence=sequence,enabled=False,baseLinear=0.,baseAngular=0.,
                    toolLinear=[0.,0.,0.],toolAngular=[0.,0.,0.])
        packet.update(values);output.sendto(json.dumps(packet).encode(),('127.0.0.1',15098))
    result={'passed':False}
    try:
        assert wait(lambda:state.get('motion',{}).get('target') and state.get('mode') and buffer.can_transform('gazebo_world','gripper_link',Time()),10)
        target=state['motion']['target'];n=target['normal'];center=target['position']
        tangent=[1.-n[0]*n[0],-n[0]*n[1],-n[0]*n[2]];length=math.hypot(*tangent);tangent=[v/length for v in tangent]
        def pose():
            t=buffer.lookup_transform('gazebo_world','gripper_link',Time()).transform
            q=(t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w)
            p=[a+b for a,b in zip((t.translation.x,t.translation.y,t.translation.z),rotate(q,(0.,0.,-.22875)))]
            d=dot([a-b for a,b in zip(p,center)],n)
            radial=math.sqrt(sum((a-b-d*c)**2 for a,b,c in zip(p,center,n)))
            angle=math.degrees(math.acos(max(-1.,min(1.,-dot(rotate(q,(0.,0.,-1.)),n)))))
            sample={'tip':p,'distance':d,'lateral':radial,'angle':angle,'time':time.monotonic()}
            samples.append(sample);return sample
        def mode(name):
            send(requestMode=name)
            assert wait(lambda:state.get('mode',{}).get('mode')==name and not state['mode'].get('pending'),5),state.get('mode')
            assert not state['mode'].get('automaticEnabled'), 'Selecting a mode started an automatic approach'
            print('MODE',name,flush=True)
        def assisted(command,seconds,predicate=lambda p:False,align=False,mouse=True,speed=.03):
            end_sim=node.get_clock().now().nanoseconds/1e9+seconds
            end_wall=time.monotonic()+max(30.,seconds*5.);next_send=0.
            while time.monotonic()<end_wall and node.get_clock().now().nanoseconds/1e9<end_sim:
                rclpy.spin_once(node,timeout_sec=.01);p=pose()
                if time.monotonic()>=next_send:
                    point,advance=command(p)
                    send(assisted=True,enabled=True,targetId=target['id'],targetLastSeen=target['lastSeen'],
                         planeTarget=point,advance=advance,speed=speed,alignNormal=align,mouseActive=mouse)
                    next_send=time.monotonic()+.05
                if predicate(p):return p
            return pose()
        def release():
            send(enabled=False)
            wait(lambda:False,.5)
        mode('assisted')
        p=assisted(lambda p:(p['tip'],-1.),8,lambda p:p['distance']>.04,mouse=False)
        assert p['distance']>.04,'X did not retreat at least 4 cm along the normal'
        release();result['retreat_distance_m']=p['distance']
        print('ASSISTED_RETREAT',p,flush=True)
        # Introduce a small manual tilt, then verify automatic normal alignment
        # holds the physical finger-front point while correcting it.
        mode('manual')
        end=node.get_clock().now().nanoseconds/1e9+.5
        wall_end=time.monotonic()+10.
        while time.monotonic()<wall_end and node.get_clock().now().nanoseconds/1e9<end:
            send(enabled=True,toolAngular=[0.,.16,0.]);wait(lambda:False,.05)
        release();before=pose();result['initial_tilt_deg']=before['angle']
        mode('assisted')
        # No mouse/translation: the B latch alone must maintain orientation.
        p=assisted(lambda p:(p['tip'],0.),8,lambda p:p['angle']<1.,align=True,mouse=False)
        result['aligned_error_deg']=p['angle'];result['alignment_tip_drift_m']=math.dist(before['tip'],p['tip'])
        assert p['angle']<1.5,'Assisted normal alignment failed'
        assert result['alignment_tip_drift_m']<.008,'Orientation correction moved the contact point'
        print('ASSISTED_B_ALIGNMENT',p,flush=True)
        before_tip=p['tip'];before_joints=dict(state['joints'])
        p=assisted(lambda p:(p['tip'],0.),3.,align=True,mouse=False)
        result['continuous_posture_tip_drift_m']=math.dist(before_tip,p['tip'])
        result['continuous_posture_max_joint_change_rad']=max(abs(state['joints'][f'arm_{i}_joint']-before_joints[f'arm_{i}_joint']) for i in range(1,8))
        assert result['continuous_posture_tip_drift_m']<.003,'Continuous posture motion moved the fingertip'
        assert result['continuous_posture_max_joint_change_rad']>.002,'No continuous joint reconfiguration occurred'
        assert p['angle']<1.5,'Posture motion lost normal alignment'
        print('CONTINUOUS_POSTURE_HOLD',p,flush=True)
        d=p['distance'];line=[a+d*b for a,b in zip(center,n)]
        p=assisted(lambda p:(line,0.),8,lambda p:p['lateral']<.003,align=True)
        assert p['lateral']<.003,'Cursor did not centre the tool'
        # Follow a continuously moving mouse goal, measuring actual output gaps
        # rather than only checking whether a final position was eventually reached.
        anchor=list(p['tip']);probe_start=node.get_clock().now().nanoseconds/1e9
        probe_wall=time.monotonic();probe_index=len(atomic)
        def cursor_sweep(_pose):
            elapsed=max(0.,node.get_clock().now().nanoseconds/1e9-probe_start)
            return [a+(.010+.010*elapsed)*b for a,b in zip(anchor,tangent)],0.
        p=assisted(cursor_sweep,3.,align=True)
        packets=[packet for stamp,packet in atomic[probe_index:] if stamp>probe_wall+.35 and packet.get('kind')=='joint']
        assert len(packets)>20,'Too few output samples for cursor-continuity measurement'
        zero=[max(map(abs,packet['values']),default=0.)<1e-6 for packet in packets]
        result['cursor_tracking_zero_fraction']=sum(zero)/len(zero)
        longest=run=0
        for stopped in zero:
            run=run+1 if stopped else 0;longest=max(longest,run)
        result['cursor_tracking_longest_zero_gap_s']=longest*.05
        assert result['cursor_tracking_zero_fraction']<.05,'Cursor tracking still contains stop/start command gaps'
        assert math.dist(anchor,p['tip'])>.008,'Smooth cursor sweep did not move the fingertip'
        print('SMOOTH_CURSOR_TRACKING',result['cursor_tracking_zero_fraction'],p,flush=True)
        p=assisted(lambda p:(line,0.),8,lambda p:p['lateral']<.003,align=True)
        assert p['lateral']<.003,'Cursor did not return after the continuity probe'
        away=[a+.035*b for a,b in zip(line,tangent)]
        p=assisted(lambda p:(away,0.),8,lambda p:p['lateral']>.02,align=True)
        result['cursor_lateral_motion_m']=p['lateral'];result['cursor_axial_drift_m']=abs(p['distance']-d)
        assert p['lateral']>.02,'Cursor did not move across the normal plane'
        assert result['cursor_axial_drift_m']<.008,'Cursor caused unintended axial approach'
        print('ASSISTED_SIDEWAYS',p,flush=True)
        p=assisted(lambda p:(line,0.),8,lambda p:p['lateral']<.002,align=True)
        assert p['lateral']<.002,'Cursor failed to return to the approach line'
        start=len(samples)
        p=assisted(lambda p:(p['tip'],1.),60,lambda p:p['distance']<.0035,align=True,mouse=False)
        # Keep Z held at the near-plane boundary; a transient arrival is not enough.
        p=assisted(lambda p:(p['tip'],1.),8,align=True,mouse=False)
        result['final_contact_margin_m']=p['distance']
        result['minimum_axial_distance_m']=min(p['distance'] for p in samples[start:])
        assert .002<=p['distance']<.005,'Z did not slow near the configured 2 mm margin'
        assert result['minimum_axial_distance_m']>=.002,'Physical fingertip crossed the 2 mm margin'
        assert state['assist']['approachGain']<.02,'Near-flower resistance was not reported'
        print('ASSISTED_NEAR_PLANE',p,flush=True)
        # Both resistances must remain active together close to the flower.
        near_start=len(samples)
        near_away=[a+.045*b for a,b in zip(p['tip'],tangent)]
        p=assisted(lambda p:(near_away,0.),10,lambda p:p['lateral']>.03,align=True)
        assert p['lateral']>.025,'Near-plane mouse movement was incorrectly gated'
        assert state['assist']['awayGain']<.9 and state['assist']['approachGain']<.02
        result['near_plane_sideways_gain']=state['assist']['awayGain']
        assert min(s['distance'] for s in samples[near_start:])>=.002,'Sideways motion crossed the plane margin'
        line=[a+p['distance']*b for a,b in zip(center,n)]
        p=assisted(lambda p:(line,0.),10,lambda p:p['lateral']<.003,align=True)
        assert p['lateral']<.003,'Near-plane centring failed'
        p=assisted(lambda p:(p['tip'],-1.),6,lambda p:p['distance']>.04,align=True,mouse=False,speed=.06)
        assert p['distance']>.03,'Maximum-speed retreat was blocked'
        maximum_start=len(samples)
        p=assisted(lambda p:(p['tip'],1.),60,lambda p:p['distance']<.0035,align=True,mouse=False,speed=.06)
        p=assisted(lambda p:(p['tip'],1.),8,align=True,mouse=False,speed=.06)
        result['maximum_speed_minimum_margin_m']=min(s['distance'] for s in samples[maximum_start:])
        assert .002<=p['distance']<.005 and result['maximum_speed_minimum_margin_m']>=.002
        print('ASSISTED_MAX_SPEED_BOUNDARY',p,flush=True)
        release();a=pose();wait(lambda:False,.5);b=pose()
        result['release_drift_m']=math.dist(a['tip'],b['tip'])
        assert result['release_drift_m']<.003,'Releasing input did not stop motion'
        # Lose the operator stream while X is held; the independent watchdogs
        # must stop motion rather than retaining the last retreat command.
        assisted(lambda p:(p['tip'],-1.),.4,mouse=False)
        wait(lambda:False,.8);a=pose();wait(lambda:False,.5);b=pose()
        result['timeout_drift_m']=math.dist(a['tip'],b['tip'])
        assert result['timeout_drift_m']<.003,'Lost operator stream kept moving'
        mode('manual');result['passed']=True
    except Exception as error:
        result['error']=str(error);result['state']=json.loads(json.dumps(state))
    finally:
        send(enabled=False);send(requestMode='manual')
        wait(lambda:False,.4);output.close();node.destroy_node();rclpy.shutdown()
        (ROOT/'run/assisted-motion-result.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2),flush=True)
    return 0 if result['passed'] else 1


def main():
    env=dict(os.environ,ROS_DOMAIN_ID='93',GAZEBO_MASTER_URI='http://127.0.0.1:11365',ROS_LOG_DIR=str(ROOT/'run/ros_logs'))
    if '--monitor' in sys.argv:
        if os.environ.get('ROS_DOMAIN_ID')!='93':raise SystemExit('Requires isolated domain 93')
        from test_staged_flower_motion import monitor
        from check_assisted_recovery import monitor as recovery
        if '--recovery-only' in sys.argv:return recovery()
        return monitor() or check_assistance() or recovery()
    with (ROOT/'run/assisted-gazebo.log').open('w') as log,(ROOT/'run/assisted-bridge.log').open('w') as bridge_log:
        launch=subprocess.Popen(['ros2','launch','strawberry_greenhouse_sim','strawberry_tiago.launch.py','gzclient:=False','vr_bridge:=False'],cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        bridge=subprocess.Popen(['ros2','run','strawberry_greenhouse_sim','vr_state_bridge.py','--port','15099','--control-port','15098','--ros-args','-p','use_sim_time:=true'],cwd=ROOT,env=env,stdout=bridge_log,stderr=subprocess.STDOUT,start_new_session=True)
        try:return subprocess.run([sys.executable,__file__,'--monitor',*(['--recovery-only'] if '--recovery-only' in sys.argv else [])],cwd=ROOT,env=env,timeout=900).returncode
        finally:
            for process in (bridge,launch):
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=10)


if __name__=='__main__':raise SystemExit(main())
