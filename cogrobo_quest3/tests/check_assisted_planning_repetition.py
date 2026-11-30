#!/usr/bin/env python3
"""Opt-in actual-simulation repetitions through the production Assisted planner.

No native haptic SDK is opened, and no physical force is commanded. Uses the
same preparation request, ownership interlock and Assisted cylinder command as
the Touch X adapter, with fresh actual poses and the controller's own limits.
"""
import argparse,json,math,secrets,socket,sys,time
from pathlib import Path
import rclpy
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String,Bool,Int32
from sensor_msgs.msg import JointState
from strawberry_vision_msgs.msg import FlowerDetectionArray

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'haptic'))
sys.path.insert(0,str(Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'))
from policy import cylinder_command
from flower_geometry import rotate


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',action='store_true')
    parser.add_argument('--rounds',type=int,default=3);parser.add_argument('--target-id',type=int)
    parser.add_argument('--truth-name',help='Planner-only test against a named actual simulator blossom; not a camera detection')
    parser.add_argument('--vision-name',help='Choose an actual live detection matching this world flower for the test')
    parser.add_argument('--approach',action='store_true');parser.add_argument('--fresh-home',action='store_true')
    parser.add_argument('--cancel-phase',choices=('planning','execution'))
    parser.add_argument('--report',default='assisted-planning-repetition.json');args=parser.parse_args()
    if not args.run:parser.error('--run is required to move the simulated arm')
    if args.truth_name and args.vision_name:parser.error('Choose a live-vision test or a ground-truth test')
    if not 1<=args.rounds<=10:parser.error('--rounds must be between 1 and 10')
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true']);node=rclpy.create_node('check_assisted_planning_repetition')
    motion={};mode={};assistance={};haptic={};flags={};joints={};flowers={};seen={};history=[]
    metrics={'maximum_motion_heartbeat_gap_s':0.,'maximum_checked_pose_age_sim_s':0.}
    goal_status={}
    from action_msgs.msg import GoalStatusArray
    from rclpy.qos import QoSProfile,DurabilityPolicy
    def statuses(message):
        goal_status.update({bytes(s.goal_info.goal_id.uuid).hex():s.status for s in message.status_list})
    node.create_subscription(GoalStatusArray,'/execute_trajectory/_action/status',statuses,QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def receive(message,key,destination):
        now=time.monotonic()
        if key=='motion' and key in seen:metrics['maximum_motion_heartbeat_gap_s']=max(metrics['maximum_motion_heartbeat_gap_s'],now-seen[key])
        destination.clear();destination.update(json.loads(message.data));seen[key]=now
        if key=='motion' and motion.get('tipPosition') and motion.get('target'):
            history.append({'wall':time.monotonic(),'motion':dict(motion)})
    for topic,key,destination in [('flower_motion_state','motion',motion),('control_mode','mode',mode),('assisted_state','assistance',assistance),('touchx_status','haptic',haptic)]:
        node.create_subscription(String,'/strawberry/'+topic,lambda m,k=key,d=destination:receive(m,k,d),30)
    for topic in ('servo_ready','flower_scene_ready'):
        node.create_subscription(Bool,'/strawberry/'+topic,lambda m,k=topic:flags.update({k:m.data,k+'_at':time.monotonic()}),10)
    node.create_subscription(JointState,'/joint_states',lambda m:joints.update(zip(m.name,m.position)),10)
    def flower_array(message):
        flowers.clear();flowers.update({f.id:{'id':f.id,'position':[f.contact_pose.position.x,f.contact_pose.position.y,f.contact_pose.position.z],
            'normal':[-f.approach_direction.x,-f.approach_direction.y,-f.approach_direction.z],
            'lastSeen':f.last_seen,'quality':f.pose_quality,'confidence':f.confidence,'hits':f.hits,'stage':f.stage} for f in message.flowers})
    node.create_subscription(FlowerDetectionArray,'/flower_vision/flowers',flower_array,10)
    prep=node.create_publisher(String,'/strawberry/haptic_prepare_request',10)
    modes=node.create_publisher(String,'/strawberry/control_mode_request',10)
    select=node.create_publisher(Int32,'/flower_vision/select_id',10)
    params=node.create_client(GetParameters,'/strawberry_flower_assisted_controller/get_parameters')
    output=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sequence=0;input_session=secrets.token_hex(16)
    preparation_session=None;target=None;limits={};active=False
    path=ROOT/'logs'/args.report;report={'passed':False,'physical_haptic_opened':False,'runs':[]};samples=[]
    truth_spec=truth_client=truth_future=truth_pub=None;truth_at=-100.;truth_select_at=-100.
    report['target_source']={'kind':'vision'}
    vision_position=None
    if args.vision_name:
        import csv
        rows=csv.DictReader((Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_flower_vision/data/flower_ground_truth_mesh.csv').open())
        row=next((r for r in rows if r['name']==args.vision_name),None)
        if row is None:raise ValueError('Unknown expected world flower')
        vision_position=[float(row[k]) for k in ('x','y','z')]
        report['target_source']['expected_flower_name']=args.vision_name
    if args.truth_name:
        from gazebo_msgs.srv import GetEntityState
        from simulator_flower_target import target_spec,from_entity_state
        truth_spec=target_spec(args.truth_name)
        truth_client=node.create_client(GetEntityState,'/get_entity_state')
        truth_pub=node.create_publisher(FlowerDetectionArray,'/flower_vision/flowers',10)
        report['target_source']={'kind':'simulator_ground_truth','flower_name':args.truth_name}
    def save():
        report['stability_metrics']=dict(metrics)
        path.write_text(json.dumps(report,indent=2)+'\n')
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
    def geometry():
        delta=[p-c for p,c in zip(motion['tipPosition'],target['position'])]
        axial=sum(v*n for v,n in zip(delta,target['normal']))
        radial=math.sqrt(sum((v-axial*n)**2 for v,n in zip(delta,target['normal'])))
        axis=rotate(motion['toolRotation'],(1.,0.,0.))
        angle=math.degrees(math.acos(max(-1.,min(1.,-sum(v*n for v,n in zip(axis,target['normal']))))))
        return dict(axial_m=axial,radial_m=radial,normal_error_deg=angle,tip=motion['tipPosition'],pose_stamp=motion['poseStamp'])
    def heartbeat(enabled=True):
        if preparation_session:
            packet={'enabled':enabled,'session':preparation_session}
            if enabled:packet.update(targetId=target['id'],targetLastSeen=target['lastSeen'],contactMargin=limits['contact_margin'])
            prep.publish(String(data=json.dumps(packet)))
    def send(enabled=True):
        nonlocal sequence
        sequence+=1
        packet=dict(version=1,session=input_session,sequence=sequence,enabled=enabled,assisted=True,
            baseLinear=0.,baseAngular=0.,toolLinear=[0.,0.,0.],toolAngular=[0.,0.,0.],planeTarget=target['position'],
            advance=1. if enabled else 0.,speed=.06,targetId=target['id'],targetLastSeen=target['lastSeen'],
            alignNormal=True,mouseActive=True,cylinderConstraint=True)
        output.sendto(json.dumps(cylinder_command(packet,target,limits['line_tolerance'])).encode(),('127.0.0.1',15044))
    def guard():
        now=time.monotonic();assert now-seen.get('motion',0)<.6,'Motion-state heartbeat lost'
        assert now-seen.get('mode',0)<.6 and mode.get('mode')=='assisted' and not mode.get('pending'),'Assisted mode lost'
        assert not haptic.get('engaged'),'Physical haptic input owns control'
        assert motion.get('target') and motion['target']['id']==target['id'] and abs(motion['target']['lastSeen']-target['lastSeen'])<1e-6,'Locked target changed'
        age=node.get_clock().now().nanoseconds/1e9-motion['poseStamp'];assert -.1<=age<=.5,'Actual tool pose is stale'
        metrics['maximum_checked_pose_age_sim_s']=max(metrics['maximum_checked_pose_age_sim_s'],age)
    try:
        deadline=time.monotonic()+180.;future=None;last_request=-100.;home=not args.fresh_home
        while time.monotonic()<deadline:
            spin(.04);now=time.monotonic()
            desired_id=args.target_id
            if vision_position is not None:
                visible=[f for f in flowers.values() if f['hits']>=5 and f['quality']>=.2 and f['confidence']>=.5 and
                    node.get_clock().now().nanoseconds/1e9-f['lastSeen']<=.5 and math.dist(f['position'],vision_position)<.03]
                if visible:desired_id=min(visible,key=lambda f:math.dist(f['position'],vision_position))['id']
                elif motion.get('target') and motion['target'].get('locked') and math.dist(motion['target']['position'],vision_position)<.03:
                    # The ordinary controller preserves an already-observed lock
                    # through occlusion by the approaching robot tool.
                    desired_id=motion['target']['id']
                    report['target_source']['existing_vision_lock_preserved']=True
            if args.fresh_home and not home:
                from home_greenhouse import ARM_POSITIONS,TORSO_POSITION
                expected=dict(zip((f'arm_{i}_joint' for i in range(1,8)),ARM_POSITIONS));expected['torso_lift_joint']=TORSO_POSITION
                home=all(n in joints and abs(joints[n]-q)<.03 for n,q in expected.items())
            if future is not None and future.done():
                values=future.result().values
                if len(values)==2 and all(v.type==3 for v in values):limits.update(zip(('line_tolerance','contact_margin'),[v.double_value for v in values]))
                future=None
            if not limits and future is None and params.service_is_ready():future=params.call_async(GetParameters.Request(names=['line_tolerance','contact_margin']))
            if truth_spec and (not motion.get('target') or motion['target']['id']!=truth_spec['id']):
                if now-truth_select_at>1.:
                    select.publish(Int32(data=truth_spec['id']));truth_select_at=now
                if truth_future is not None:
                    if truth_future.done():
                        array,info=from_entity_state(truth_spec,truth_future.result());truth_future=None
                        age=node.get_clock().now().nanoseconds/1e9-info['entity_measurement_stamp']
                        if -.1<=age<=.5:truth_pub.publish(array);report['target_source']=info
                    elif now-truth_at>2.:
                        truth_client.remove_pending_request(truth_future);truth_future.cancel();truth_future=None
                if truth_future is None and truth_client.service_is_ready() and now-truth_at>.25:
                    request=GetEntityState.Request();request.name=truth_spec['model'];request.reference_frame='world'
                    truth_future=truth_client.call_async(request);truth_at=now
            if home and motion.get('target') and not motion.get('trajectoryActive') and flags.get('servo_ready') and flags.get('flower_scene_ready'):
                if mode.get('mode')!='assisted' and not mode.get('pending') and now-last_request>1.:
                    modes.publish(String(data='assisted'));last_request=now
                if vision_position is not None and desired_id is None:continue
                if desired_id is not None and motion['target']['id']!=desired_id:
                    if now-last_request>1.:select.publish(Int32(data=desired_id));last_request=now
                    continue
                if truth_spec and motion['target']['id']!=truth_spec['id']:continue
                if mode.get('mode')=='assisted' and not mode.get('pending') and limits:break
        else:raise RuntimeError('Initial pose/target/Assisted readiness did not complete')
        assert home and limits['contact_margin']>0. and limits['line_tolerance']>limits['contact_margin']
        report.update(initial_home_check_requested=args.fresh_home,initial_home_verified=bool(args.fresh_home and home),limits=limits,observed_flowers=list(flowers.values()))
        if args.cancel_phase:
            target=dict(motion['target']);preparation_session=secrets.token_hex(16)
            deadline=time.monotonic()+150.;reached=False
            while time.monotonic()<deadline:
                heartbeat();spin(.035);guard()
                owned=motion.get('hapticPreparationSession')==preparation_session
                phase=motion.get('phase','')
                if owned and phase=='blocked':raise RuntimeError(motion.get('reason'))
                reached=owned and (phase.startswith('planning_') if args.cancel_phase=='planning' else phase=='positioning' and bool(motion.get('goalId')))
                if reached:break
                if owned and motion.get('hapticPrepared'):raise RuntimeError('Requested cancellation stage was skipped by aligned handover')
            assert reached,'Requested cancellation phase was not reached'
            goal_id=motion.get('goalId');stopped_at=time.monotonic()
            for _ in range(6):heartbeat(False);spin(.05)
            deadline=time.monotonic()+15.
            while time.monotonic()<deadline:
                spin(.04)
                if not motion.get('trajectoryActive') and not motion.get('hapticPreparationSession') and flags.get('servo_ready'):break
            else:raise RuntimeError('Cancellation did not release its exact trajectory and restore Servo')
            settled=motion['tipPosition'][:];spin(1.5)
            assert not motion.get('trajectoryActive') and not motion.get('hapticPrepared'),'Cancelled work reactivated'
            assert math.dist(settled,motion['tipPosition'])<.001,'Tool did not stay still after cancellation'
            if goal_id:assert goal_status.get(goal_id) in (4,5,6),'Cancelled trajectory did not reach an observed terminal action status'
            # Reproduce queued old heartbeats: a revoked activation must stay off.
            for _ in range(8):heartbeat();spin(.04)
            spin(.35)
            assert not motion.get('trajectoryActive') and not motion.get('hapticPreparationSession'),'A cancelled session was reactivated by stale heartbeats'
            report['cancellation']={'phase':args.cancel_phase,'passed':True,'goal_id':goal_id,'terminal_goal_status':goal_status.get(goal_id),'release_seconds':time.monotonic()-stopped_at,'no_automatic_resume':True,'cancelled_session_replay_ignored':True}
            preparation_session=None;save()
        for round_index in range(args.rounds):
            target=dict(motion['target']);preparation_session=secrets.token_hex(16)
            run={'round':round_index+1,'target':target,'initial':geometry(),'preparation_complete':False};report['runs'].append(run);save()
            start=time.monotonic();last=-100.;owned=False
            while time.monotonic()-start<190.:
                heartbeat();spin(.035);guard();now=time.monotonic()
                owned=motion.get('hapticPreparationSession')==preparation_session
                if now-last>5.:
                    last=now;run['latest']={'phase':motion.get('phase'),'reason':motion.get('reason'),'geometry':geometry()};save()
                    print('PREPARATION',json.dumps({'round':round_index+1,**run['latest']}),flush=True)
                if owned and motion.get('phase')=='blocked':raise RuntimeError(motion.get('reason'))
                if owned and motion.get('hapticPrepared') and not motion.get('trajectoryActive') and flags.get('servo_ready'):
                    value=geometry();assert value['normal_error_deg']<3.5,'Preparation did not acquire the normal'
                    assert math.dist(motion['tipPosition'],motion['target']['standoff'])<.008,'Preparation missed its marker'
                    run.update(preparation_complete=True,preparation_seconds=now-start,prepared=value,planning=motion.get('preparationPlanning',{}));save();break
                if now-start>3. and not owned:raise RuntimeError('Preparation was not acknowledged')
            else:raise RuntimeError('Preparation timed out')
            if args.approach:
                start=time.monotonic();last=-100.;best=geometry()['axial_m'];progress=start;phase_samples=[]
                while time.monotonic()-start<300.:
                    heartbeat();send();active=True;spin(.035);guard();now=time.monotonic();value=geometry()
                    phase_samples.append(value);samples.append({'round':round_index+1,**value})
                    assert not motion.get('trajectoryActive'),'Trajectory owner unexpectedly acquired the arm during free control'
                    assert value['normal_error_deg']<3.5,'Normal alignment lost during approach'
                    assert value['radial_m']<=limits['line_tolerance']+.0001,'Tool crossed its cylinder'
                    assert value['axial_m']>=limits['contact_margin']-.0001,'Tool crossed its contact margin'
                    if value['axial_m']<best-.00002:best=value['axial_m'];progress=now
                    if now-last>5.:
                        last=now;run['latest']={'phase':'approaching','geometry':value,'reason':assistance.get('reason')};save();print('APPROACH',json.dumps({'round':round_index+1,**run['latest']}),flush=True)
                    if value['axial_m']<=limits['contact_margin']+.0002 and value['radial_m']<.002:break
                    if now-start>30. and now-progress>45.:raise RuntimeError('Existing Assisted controller stopped progressing before the approach endpoint')
                else:raise RuntimeError('Approach did not reach its existing limit')
                run.update(approach_complete=True,approach_seconds=now-start,maximum_radial_m=max(v['radial_m'] for v in phase_samples),maximum_normal_error_deg=max(v['normal_error_deg'] for v in phase_samples))
            for _ in range(6):
                if active:send(False)
                heartbeat();spin(.05)
            active=False
            for _ in range(6):heartbeat(False);spin(.05)
            preparation_session=None;spin(.5)
            assert not motion.get('trajectoryActive') and flags.get('servo_ready'),'Planner did not release the arm and restore Servo'
            run.update(final=geometry(),passed=True);save();print('ROUND_COMPLETE',json.dumps(run),flush=True)
        report['passed']=True
    except BaseException as error:
        report.update(error=str(error),motion=dict(motion),assistance=dict(assistance));print('REPETITION_ERROR',str(error),flush=True)
    finally:
        if target is not None:
            for _ in range(6):
                if active:send(False)
                heartbeat(False);spin(.05)
        report['final_mode']=dict(mode);save()
        if truth_spec:
            select.publish(Int32(data=-1));spin(.15)
        path.with_suffix('.samples.jsonl').write_text('\n'.join(json.dumps(v) for v in samples)+'\n')
        path.with_suffix('.states.jsonl').write_text('\n'.join(json.dumps(v) for v in history)+'\n')
        print('REPETITION_RESULT',json.dumps(report),flush=True)
        output.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    if not report.get('passed'):raise SystemExit(1)


if __name__=='__main__':main()
