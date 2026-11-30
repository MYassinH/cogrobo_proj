"""Exercise the opt-in planner path without ROS initialization or robot commands."""
import json,sys,time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import unittest
SCRIPTS=Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'
sys.path.insert(0,str(SCRIPTS))
from flower_motion_controller import FlowerMotionController
from flower_motion import LockedFlower
from flower_geometry import Transform
from std_msgs.msg import String
from action_msgs.msg import GoalStatus
from moveit_msgs.msg import PositionConstraint

class PreparationTests(unittest.TestCase):
    def setUp(self):
        self.node=object.__new__(FlowerMotionController);n=self.node
        n.haptic_preparing=False;n.haptic_prepared=False;n.haptic_session='';n.haptic_seen=-100.
        n.haptic_joint_model=SimpleNamespace()
        n.haptic_original_lock=None;n.actual_mode={'mode':'assisted','pending':''};n.actual_mode_at=time.monotonic()
        n.lock=LockedFlower(7,Transform((0.,0.,0.),(0.,0.,0.,1.)),(1.,0.,0.),(.15,0.,0.),12.)
        self.original=n.lock;n.tip=Transform((.1,.08,.03),(0.,0.,0.,1.))
        n.owns_arm=n.running=n.mode_enabled=False
        n.update_pose=Mock();n.on_mode=Mock();n.abort=Mock();n.release_arm=Mock()
        self.session='a'*32

    def request(self,**changes):
        packet={'enabled':True,'session':self.session,'targetId':7,'targetLastSeen':12.};packet.update(changes)
        self.node.on_haptic_prepare(String(data=json.dumps(packet)))

    def test_activation_captures_actual_marker_and_uses_existing_start(self):
        self.request();n=self.node
        self.assertTrue(n.haptic_preparing)
        self.assertEqual(n.lock.standoff,(.1,0.,0.))
        self.assertIs(n.haptic_original_lock,self.original)
        self.assertTrue(n.on_mode.call_args.args[0].data)

    def test_heartbeat_does_not_restart_motion_or_move_marker(self):
        self.request();self.node.tip=Transform((.2,.1,0.),(0.,0.,0.,1.));self.request()
        self.node.on_mode.assert_called_once()
        self.assertEqual(self.node.lock.standoff,(.1,0.,0.))

    def test_other_session_cannot_cancel_or_keep_alive(self):
        self.request();n=self.node;previous=n.haptic_seen
        self.request(session='b'*32,enabled=False);self.assertTrue(n.haptic_preparing)
        self.request(session='b'*32);self.assertEqual(n.haptic_seen,previous)

    def test_cancelled_session_cannot_restart_from_a_queued_heartbeat(self):
        self.request();self.request(enabled=False);self.request()
        self.assertFalse(self.node.haptic_preparing)
        self.node.on_mode.assert_called_once()
        self.request(session='b'*32)
        self.assertTrue(self.node.haptic_preparing)
        self.assertEqual(self.node.on_mode.call_count,2)

    def test_disable_before_activation_revokes_late_enable(self):
        self.request(enabled=False);self.request()
        self.assertFalse(self.node.haptic_preparing)
        self.node.on_mode.assert_not_called()

    def test_expired_session_requires_a_new_activation_session(self):
        self.request();self.node.stop_haptic_prepare('Heartbeat lost');self.request()
        self.assertFalse(self.node.haptic_preparing)
        self.request(session='b'*32)
        self.assertTrue(self.node.haptic_preparing)

    def test_toggle_off_cancels_and_restores_original_target(self):
        self.request();self.request(enabled=False);n=self.node
        self.assertFalse(n.haptic_preparing);self.assertFalse(n.mode_enabled)
        self.assertIs(n.lock,self.original);n.abort.assert_called_once()

    def test_missing_joint_model_cannot_start_preparation(self):
        self.node.haptic_joint_model=None;self.request()
        self.assertFalse(self.node.haptic_preparing);self.node.on_mode.assert_not_called()

    def test_manual_mode_stale_mode_and_pending_mode_cannot_start(self):
        for mode,age in [({'mode':'manual'},0),({'mode':'assisted'},1),({'mode':'assisted','pending':'manual'},0)]:
            self.node.actual_mode=mode;self.node.actual_mode_at=time.monotonic()-age
            self.request();self.assertFalse(self.node.haptic_preparing)
        self.node.on_mode.assert_not_called()

    def test_existing_arm_owner_and_wrong_target_cannot_start(self):
        self.node.owns_arm=True;self.request();self.assertFalse(self.node.haptic_preparing)
        self.node.owns_arm=False;self.request(targetId=8);self.assertFalse(self.node.haptic_preparing)
        self.request(targetLastSeen=13.);self.assertFalse(self.node.haptic_preparing)

    def test_finished_alignment_returns_to_servo_without_approach(self):
        n=self.node;self.request();n.stage='aligning';n.lock=self.original
        n.tip=Transform(n.lock.standoff,(0.,0.,0.,1.));n.wrist=n.tip;n.aligned_q=n.wrist.rotation
        n.plan_stage=Mock()
        result=SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,result=SimpleNamespace(error_code=SimpleNamespace(val=1)))
        n.execution_done(result)
        self.assertTrue(n.haptic_prepared);self.assertEqual(n.phase,'prepared')
        n.release_arm.assert_called_once();n.plan_stage.assert_not_called()

    def test_alignment_endpoint_error_cannot_handover(self):
        n=self.node;self.request();n.stage='aligning';n.wrist=n.tip;n.aligned_q=n.wrist.rotation
        with self.assertRaises(ValueError):
            n.execution_done(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,result=SimpleNamespace(error_code=SimpleNamespace(val=1))))
        self.assertFalse(n.haptic_prepared);n.release_arm.assert_not_called()


sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'haptic'))
from bridge import HapticBridge
from policy import GuidanceStage

class BridgePreparationTests(unittest.TestCase):
    def setUp(self):
        self.a=SimpleNamespace(prepare_session='a'*32,prepare_started=99.,prepare_pub=Mock(),
            motion={'hapticPreparationSession':'a'*32,'hapticPrepared':True,'trajectoryActive':False,'phase':'prepared'},
            guidance=GuidanceStage(),servo=True,servo_at=100.,limits={'contact_margin':.002})
        self.target={'id':7,'lastSeen':12.,'standoff':[.1,0.,0.]}

    def prepare(self,tip=(.1,0.,0.),angle=.02,now=100.):
        return HapticBridge.prepare(self.a,self.target,tip,angle,now)

    def test_only_measured_endpoint_and_released_arm_can_handover(self):
        self.a.motion['trajectoryActive']=True
        self.assertFalse(self.prepare())
        self.a.motion['trajectoryActive']=False;self.a.servo=False
        self.assertFalse(self.prepare())
        self.a.servo=True
        self.assertFalse(self.prepare(tip=(.1,.02,0.)))
        self.assertFalse(self.prepare(angle=.1))
        self.assertTrue(self.prepare())
        self.assertEqual(self.a.guidance.phase,'free')

    def test_stale_servo_ready_cannot_handover(self):
        self.a.servo_at=99.
        self.assertFalse(self.prepare())

    def test_blocked_planner_does_not_release_translation(self):
        self.a.motion.update(phase='blocked',reason='No collision-free connector')
        with self.assertRaisesRegex(ValueError,'No collision-free connector'):self.prepare()

    def test_unacknowledged_controller_times_out_and_cancellation_is_specific(self):
        self.a.motion={};self.assertFalse(self.prepare())
        with self.assertRaisesRegex(ValueError,'did not acknowledge'):self.prepare(now=102.)
        HapticBridge.cancel_preparation(self.a)
        message=json.loads(self.a.prepare_pub.publish.call_args.args[0].data)
        self.assertEqual(message,{'enabled':False,'session':'a'*32})
        self.assertIsNone(self.a.prepare_session)

class PlannerBoundaryTests(unittest.TestCase):
    def test_orientation_is_free_only_for_haptic_positioning_connector(self):
        for haptic,stage,count in [(False,'positioning',1),(True,'positioning',0),(True,'aligning',1)]:
            planner=Mock();planner.service_is_ready.return_value=True
            n=SimpleNamespace(planner=planner,world_from_base=Transform((0.,0.,0.),(0.,0.,0.,1.)),
                stage_goal=Transform((.1,0.,0.),(0.,0.,0.,1.)),group='arm',base_frame='base_link',
                wrist_frame='arm_tool_link',wrist_from_tip=Transform((.24,0.,0.),(0.,0.,0.,1.)),
                queue=Mock(),connector_ready=Mock(),haptic_preparing=haptic,stage=stage)
            n.haptic_plane_constraint=Mock(return_value=PositionConstraint())
            FlowerMotionController.plan_connector(n)
            constraint=planner.call_async.call_args.args[0].motion_plan_request.goal_constraints[0]
            self.assertEqual(len(constraint.orientation_constraints),count)
            self.assertAlmostEqual(constraint.position_constraints[0].target_point_offset.x,.24)
            request=planner.call_async.call_args.args[0].motion_plan_request
            self.assertEqual(len(request.path_constraints.position_constraints),int(haptic))

    def test_contact_box_bottom_matches_the_actual_plane_for_multiple_normals(self):
        from flower_geometry import compose
        for normal in [(1.,0.,0.),(0.,0.,1.),(.6,0.,.8)]:
            center=(.2,.3,.4)
            n=SimpleNamespace(lock=SimpleNamespace(normal=normal,contact=Transform(center,(0.,0.,0.,1.))),
                tip=Transform(tuple(c+.1*v for c,v in zip(center,normal)),(0.,0.,0.,1.)),
                haptic_margin=.005,haptic_floor=.005,base_frame='base_link',wrist_frame='arm_tool_link',
                wrist_from_tip=Transform((.24,0.,0.),(0.,0.,0.,1.)),
                world_from_base=Transform((.1,-.2,0.),(0.,0.,.34289780745545134,.9393727128473789)))
            constraint=FlowerMotionController.haptic_plane_constraint(n)
            pose=constraint.constraint_region.primitive_poses[0]
            box=Transform((pose.position.x,pose.position.y,pose.position.z),
                          (pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w))
            bottom=compose(n.world_from_base,compose(box,Transform((0.,0.,-1.),(0.,0.,0.,1.))))
            distance=sum((p-c)*v for p,c,v in zip(bottom.translation,center,normal))
            self.assertAlmostEqual(distance,.005-1e-6,places=9)

    def test_contact_plane_check_uses_actual_margin_before_execution(self):
        from geometry_msgs.msg import PoseStamped
        from unittest.mock import patch
        lock=LockedFlower(7,Transform((0.,0.,0.),(0.,0.,0.,1.)),(1.,0.,0.),(.15,0.,0.),12.)
        for endpoint,accepted in [(.004,False),(.006,True)]:
            pose=PoseStamped();pose.pose.position.x=endpoint;pose.pose.orientation.w=1.
            future=Mock();future.result.return_value=SimpleNamespace(error_code=SimpleNamespace(val=1),pose_stamped=[pose])
            n=SimpleNamespace(retime_jobs=[future],reference_from_tip=Transform((0.,0.,0.),(0.,0.,0.,1.)),
                haptic_preparing=True,haptic_margin=.005,lock=lock,tip=Transform((.15,0.,0.),(0.,0.,0.,1.)),
                world_from_base=Transform((0.,0.,0.),(0.,0.,0.,1.)),stage='positioning',final_speed=.005,
                speed=.03,retime_trajectory=object(),prepare_execution=Mock())
            with patch('flower_motion_controller.scale_trajectory_from_tip',return_value='retimed'):
                if accepted:
                    FlowerMotionController.retiming_ready(n);n.prepare_execution.assert_called_once_with('retimed')
                else:
                    with self.assertRaisesRegex(ValueError,'contact plane'):FlowerMotionController.retiming_ready(n)
                    n.prepare_execution.assert_not_called()

class ConnectorRetryTests(unittest.TestCase):
    def test_only_haptic_positioning_retries_and_remains_bounded(self):
        response=SimpleNamespace(motion_plan_response=SimpleNamespace(error_code=SimpleNamespace(val=-2),trajectory=SimpleNamespace(joint_trajectory=SimpleNamespace(points=[]))))
        for haptic,stage,attempt,retry in [(True,'positioning',1,True),(True,'positioning',3,False),(False,'positioning',1,False),(True,'aligning',1,False)]:
            n=SimpleNamespace(haptic_preparing=haptic,stage=stage,haptic_connector_attempt=attempt,plan_connector=Mock())
            if retry:
                FlowerMotionController.connector_ready(n,response);n.plan_connector.assert_called_once()
            else:
                with self.assertRaisesRegex(ValueError,'No collision-free connector'):FlowerMotionController.connector_ready(n,response)
                n.plan_connector.assert_not_called()

if __name__=='__main__':unittest.main()
