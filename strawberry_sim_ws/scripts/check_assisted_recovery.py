"""Reproduce the reported shoulder-limit posture in the isolated motion fixture."""
import json
import math
import os
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
# Measured from the user's stopped simulator. Only the isolated test uses this pose.
STUCK_ARM=(.3609258146467109,.9176871718351816,-.9484065156263322,2.0581663187410832,
           -.5754394402548559,.39989459893666,.37703583687155007)


def monitor():
    if os.environ.get('ROS_DOMAIN_ID')!='93':raise RuntimeError('Recovery test requires isolated ROS domain 93')
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool,String
    from std_srvs.srv import Trigger
    from moveit_msgs.srv import GetMotionPlan
    from moveit_msgs.msg import Constraints,JointConstraint
    from moveit_msgs.action import ExecuteTrajectory
    from tf2_ros import Buffer,TransformListener
    sys.path.insert(0,str(ROOT/'src/strawberry_greenhouse_sim/scripts'))
    from flower_geometry import rotate
    from flower_posture import ArmPosture
    posture_model=ArmPosture((ROOT/'vr_preview/robot_description.urdf').read_text())
    rclpy.init();node=rclpy.create_node('assisted_joint_limit_recovery_fixture',parameter_overrides=[Parameter('use_sim_time',value=True)])
    buffer=Buffer();listener=TransformListener(buffer,node);state={}
    for topic,key in [('/strawberry/control_mode','mode'),('/strawberry/flower_motion_state','motion'),('/strawberry/assisted_state','assist')]:
        node.create_subscription(String,topic,lambda m,k=key:state.update({k:json.loads(m.data)}),10)
    node.create_subscription(JointState,'/joint_states',lambda m:state.update(joints=dict(zip(m.name,m.position))),qos_profile_sensor_data)
    node.create_subscription(Bool,'/strawberry/servo_ready',lambda m:state.update(servo=m.data),10)
    node.create_subscription(Bool,'/strawberry/flower_scene_ready',lambda m:state.update(scene=m.data),10)
    node.create_subscription(TwistStamped,'/strawberry/assisted_twist',lambda m:state.update(angular=[m.twist.angular.x,m.twist.angular.y,m.twist.angular.z]),10)
    request_mode=node.create_publisher(String,'/strawberry/control_mode_request',10)
    operator=node.create_publisher(String,'/strawberry/assisted_input',10)
    planner=node.create_client(GetMotionPlan,'/plan_kinematic_path')
    stop=node.create_client(Trigger,'/servo_node/stop_servo');start=node.create_client(Trigger,'/servo_node/start_servo')
    execute=ActionClient(node,ExecuteTrajectory,'/execute_trajectory')
    result={'passed':False}
    def wait(predicate,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            if predicate():return True
        return False
    def service(client,request,seconds=10):
        assert client.wait_for_service(timeout_sec=5)
        future=client.call_async(request);assert wait(future.done,seconds)
        return future.result()
    def release():
        operator.publish(String(data=json.dumps({'enabled':False,'planeTarget':[0.,0.,0.],
            'advance':0.,'speed':.03,'targetId':-1,'targetLastSeen':0.})))
        wait(lambda:False,.4)
    try:
        assert wait(lambda:state.get('servo') and state.get('scene') and state.get('motion',{}).get('target') and state.get('joints') and planner.service_is_ready(),75)
        request_mode.publish(String(data='manual'))
        assert wait(lambda:state.get('mode',{}).get('mode')=='manual' and not state['mode'].get('pending'),5)
        assert not state['motion']['trajectoryActive']
        # Plan and execute the measured posture with collision checking; Servo is
        # paused and no operator input exists in this test's isolated domain.
        assert service(stop,Trigger.Request()).success
        request=GetMotionPlan.Request();motion=request.motion_plan_request
        motion.group_name='arm';motion.pipeline_id='ompl';motion.start_state.is_diff=True
        motion.allowed_planning_time=8.;motion.num_planning_attempts=3
        motion.max_velocity_scaling_factor=.15;motion.max_acceleration_scaling_factor=.10
        goal=Constraints()
        for i,value in enumerate(STUCK_ARM,1):
            goal.joint_constraints.append(JointConstraint(joint_name=f'arm_{i}_joint',position=value,
                tolerance_above=.001,tolerance_below=.001,weight=1.))
        motion.goal_constraints=[goal]
        plan=service(planner,request,15).motion_plan_response
        assert plan.error_code.val==1,'Cannot collision-check the reported posture'
        assert execute.wait_for_server(timeout_sec=5)
        future=execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=plan.trajectory));assert wait(future.done,5)
        handle=future.result();assert handle.accepted
        future=handle.get_result_async();assert wait(future.done,90)
        assert future.result().status==4 and future.result().result.error_code.val==1
        assert service(start,Trigger.Request()).success
        assert wait(lambda:buffer.can_transform('gazebo_world','gripper_link',Time()) and state.get('scene'),5)
        target=state['motion']['target'];normal=target['normal'];center=target['position']
        def pose():
            tf=buffer.lookup_transform('gazebo_world','gripper_link',Time()).transform
            q=(tf.rotation.x,tf.rotation.y,tf.rotation.z,tf.rotation.w)
            tip=[a+b for a,b in zip((tf.translation.x,tf.translation.y,tf.translation.z),rotate(q,(0.,0.,-.22875)))]
            axial=sum((a-b)*c for a,b,c in zip(tip,center,normal))
            lateral=math.sqrt(sum((a-b-axial*c)**2 for a,b,c in zip(tip,center,normal)))
            angle=math.degrees(math.acos(max(-1.,min(1.,-sum(a*b for a,b in zip(rotate(q,(0.,0.,-1.)),normal))))))
            q=[state['joints'][name] for name in posture_model.names]
            return {'tip':tip,'distance':axial,'lateral':lateral,'angle':angle,'q2':state['joints']['arm_2_joint'],
                    'joint_margin':float(min(posture_model.margins(q)))}
        def drive(advance,seconds,predicate,cursor=None,align=True):
            end=node.get_clock().now().nanoseconds/1e9+seconds;wall=time.monotonic()+max(30.,seconds*5);next_send=0.
            while time.monotonic()<wall and node.get_clock().now().nanoseconds/1e9<end:
                rclpy.spin_once(node,timeout_sec=.01);p=pose()
                if time.monotonic()>=next_send:
                    operator.publish(String(data=json.dumps({'enabled':True,'planeTarget':cursor or p['tip'],'advance':advance,
                        'speed':.03,'targetId':target['id'],'targetLastSeen':target['lastSeen'],'receivedAt':time.monotonic(),
                        'alignNormal':align,'mouseActive':cursor is not None})))
                    next_send=time.monotonic()+.05
                if predicate(p):return p
            return pose()
        request_mode.publish(String(data='assisted'))
        assert wait(lambda:state.get('mode',{}).get('mode')=='assisted' and not state['mode'].get('pending'),5)
        result['seed_pose']=pose()
        seed=result['seed_pose']
        blocked=drive(0.,15,lambda p:state.get('assist',{}).get('postureActive',False) and
                      (p['q2']<seed['q2']-.01 or p['angle']<seed['angle']-3.))
        optimized=not state.get('assist',{}).get('alignmentPaused',False)
        if optimized:
            assert blocked['q2']<seed['q2']-.005 or blocked['angle']<seed['angle']-3.,'Posture optimisation made no recovery progress'
            assert math.dist(blocked['tip'],seed['tip'])<.008,'Posture optimisation moved the fingertip'
        else:
            assert state.get('assist',{}).get('alignmentPaused'), 'The reported joint-limit halt was not reproduced'
        result['recovery_mechanism']='continuous_nullspace' if optimized else 'joint_limit_latch'
        result['blocked_pose']=blocked
        escaped=drive(1.,8,lambda p:p['distance']<blocked['distance']-.025)
        result['escaped_pose']=escaped
        assert escaped['distance']<blocked['distance']-.02,'Joint-limit recovery did not allow operator repositioning'
        if optimized:
            assert escaped['joint_margin']>.0005,'Optimised recovery reached a Servo joint cutoff'
            assert escaped['angle']<blocked['angle']-2.,'Optimised recovery failed to continue pointing correction'
        else:
            assert escaped['q2']<blocked['q2']-.02,'Recovery did not move the shoulder away from its upper limit'
            assert state['assist'].get('alignmentPaused'),'Blocked rotation resumed during the same gesture'
            assert math.hypot(*state['angular'])<1e-6,'Automatic rotation fought operator recovery'
        # Retry is explicit B off/on, rather than releasing translation keys.
        release();before=pose()
        retried=drive(0.,10,lambda p:p['angle']<before['angle']-5.)
        result['retry_pose']=retried
        # A local Servo correction cannot guarantee a globally reachable posture.
        # Verify that retry resumes, while keeping any subsequent safety halt.
        assert retried['angle']<before['angle']-3.,'Releasing input did not re-enable alignment'
        result['alignment_limit_after_retry']=bool(state.get('assist',{}).get('alignmentPaused'))
        result['passed']=True
    except Exception as error:
        result.update(error=str(error),state=json.loads(json.dumps(state)))
    finally:
        release();request_mode.publish(String(data='manual'));wait(lambda:False,.4)
        node.destroy_node();rclpy.shutdown()
        (ROOT/'run/assisted-recovery-result.json').write_text(json.dumps(result,indent=2)+'\n')
        print('JOINT_LIMIT_RECOVERY',json.dumps(result,indent=2),flush=True)
    return 0 if result['passed'] else 1
