import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'haptic'))
from policy import Clutch, GuidanceStage, vector, flower_axes, dot


class HapticPolicyTest(unittest.TestCase):
    def setUp(self):
        self.policy=Clutch(.5,.03)
        self.target={'id':7,'lastSeen':12.,'position':[0.,0.,0.],'normal':[1.,0.,0.]}
        self.tip=(.15,0.,.3)
        self.axes=((0.,-1.,0.),(0.,0.,1.),(-1.,0.,0.))
        self.sample={'position_m':[0.,0.,0.],'buttons':0,'calibrated':True}

    def step(self,ready=True):
        return self.policy.step(self.sample,ready,self.target,self.tip,self.axes)

    def engage(self):
        self.assertIsNone(self.step())
        self.sample['buttons']=1
        return self.step()

    def test_toggle_remains_active_after_physical_button_release(self):
        self.sample['engaged']=False;self.step()
        self.sample.update(engaged=True,buttons=1)
        self.assertIsNotNone(self.step())
        self.sample['buttons']=0
        self.assertIsNotNone(self.step())
        self.sample.update(engaged=False,buttons=1)
        self.assertIsNone(self.step())
        self.assertIsNone(self.policy.anchor)

    def test_invalid_toggle_state_is_rejected(self):
        self.sample['engaged']=1
        with self.assertRaises(ValueError):self.step()

    def test_initial_hold_does_not_move_robot(self):
        self.sample['buttons']=1
        self.assertIsNone(self.step())
        self.assertTrue(self.policy.must_release)

    def test_clutch_does_not_jump_and_maps_axes(self):
        command=self.engage()
        self.assertEqual(command['planeTarget'],list(self.tip))
        self.assertEqual(command['advance'],0.)
        self.sample['position_m']=[.04,.02,-.02]
        command=self.step()
        for actual,expected in zip(command['planeTarget'],[.16,-.02,.31]):self.assertAlmostEqual(actual,expected)
        self.assertLess(command['advance'],0) # physical forward maps to free outward here.

    def test_inward_and_retreat_use_existing_advance(self):
        self.engage();self.sample['position_m']=[0.,0.,.02]
        self.assertGreater(self.step()['advance'],0.)
        self.sample['position_m']=[0.,0.,-.02]
        self.assertLess(self.step()['advance'],0.)

    def test_release_and_regrip_reanchors(self):
        self.engage();self.sample['position_m']=[.1,0.,0.];self.step()
        self.sample['buttons']=0;self.assertIsNone(self.step())
        self.sample['buttons']=1
        self.assertEqual(self.step()['planeTarget'],list(self.tip))

    def test_mode_and_tracking_loss_require_release(self):
        self.engage();self.assertIsNone(self.step(False))
        self.assertIsNone(self.step(True))
        self.sample['buttons']=0;self.step();self.sample['buttons']=1
        self.assertIsNotNone(self.step())

    def test_calibration_loss_requires_release(self):
        self.engage();self.sample['calibrated']=False;self.assertIsNone(self.step())
        self.sample['calibrated']=True;self.assertIsNone(self.step())

    def test_target_change_does_not_move_new_target(self):
        self.engage();self.target['lastSeen']+=1
        self.assertIsNone(self.step())

    def test_excessive_demand_disengages(self):
        self.engage();self.sample['position_m']=[1.,0.,0.]
        self.assertIsNone(self.step());self.assertTrue(self.policy.must_release)

    def test_feedback_uses_authoritative_simulation_limits(self):
        self.engage()
        limits={'line_tolerance':.025,'resistance_scale':.010,'resistance_distance':.05,'contact_margin':.002}
        geometry=self.policy.geometry(self.target,self.tip,limits)
        self.assertEqual(geometry['line_tolerance'],.05)
        self.assertEqual(geometry['contact_margin'],.004)
        self.assertEqual(geometry['resistance_distance'],.1)
        self.assertEqual(geometry['proxy'],self.sample['position_m'])
        n=geometry['normal'];self.assertAlmostEqual(sum(v*v for v in n),1.)
        # Device displacement and robot displacement share a power-consistent
        # rotation; normal distances scale exactly, without axis/sign swapping.
        center=geometry['center'];proxy=geometry['proxy']
        axial=sum((a-b)*c for a,b,c in zip(proxy,center,n))
        self.assertAlmostEqual(axial,.15/self.policy.scale)
        limits['line_tolerance']=.017
        self.assertEqual(self.policy.geometry(self.target,self.tip,limits)['line_tolerance'],.034)

    def test_invalid_sensor_values_are_rejected(self):
        for invalid in [[math.nan,0.,0.],[math.inf,0.,0.],[0.,0.],[True,0.,0.]]:
            with self.assertRaises(ValueError):vector(invalid)

    def test_normal_frame_has_intuitive_forward_and_orthonormal_axes(self):
        for normal in [(-1.,0.,0.),(0.,-1.,0.),(0.,0.,1.),(0.,0.,-1.)]:
            axes=flower_axes(normal)
            for i in range(3):
                for j in range(3):self.assertAlmostEqual(dot(axes[i],axes[j]),1. if i==j else 0.)
            self.assertEqual(tuple(axes[2]),normal)
            policy=Clutch();sample={'position_m':[0.,0.,0.],'buttons':0,'calibrated':True}
            tip=tuple(.15*x for x in normal)
            target=dict(self.target,normal=list(normal),position=[0.,0.,0.])
            policy.step(sample,True,target,tip,axes);sample['buttons']=1
            policy.step(sample,True,target,tip,axes);sample['position_m'][2]=-.03
            command=policy.step(sample,True,target,tip,axes)
            self.assertGreater(command['advance'],0.)
            self.assertAlmostEqual(dot(command['planeTarget'],normal),.12)
            self.assertEqual(command['speed'],.06)


class GuidanceStageTest(unittest.TestCase):
    def setUp(self):
        self.stage=GuidanceStage()
        self.target={'id':7,'lastSeen':12.,'position':[0.,0.,0.],'normal':[1.,0.,0.]}
        self.command={'planeTarget':[.1,.09,.02],'advance':1.,'speed':.06,'targetId':7,'targetLastSeen':12.}

    def observe(self,now,tip=(.15,.002,0.),angle=.3):
        return self.stage.observe(self.target,tip,.025,now,angle)

    def align(self):
        self.observe(0.);self.observe(.16)
        self.assertEqual(self.stage.phase,'aligning')

    def test_positioning_reaches_marker_without_advancing(self):
        self.observe(0.,(.15,.08,.04))
        command=self.stage.acquisition_command(self.command,(.15,.08,.04),self.target)
        self.assertEqual(command['planeTarget'],[.15,0.,0.])
        self.assertEqual(command['advance'],0.)
        self.assertEqual(command['speed'],.06)

    def test_correct_orientation_cannot_skip_positioning(self):
        self.observe(0.,(.15,.08,0.),0.)
        self.observe(1.,(.15,.08,0.),0.)
        self.assertEqual(self.stage.phase,'positioning')

    def test_alignment_holds_measured_marker_position(self):
        self.align()
        command=self.stage.acquisition_command(self.command,(.15,.002,0.),self.target)
        self.assertEqual(command['planeTarget'],[.15,.002,0.])
        held=self.stage.acquisition_command(self.command,(.151,.003,.001),self.target)
        self.assertEqual(held['planeTarget'],command['planeTarget'])

    def test_free_control_requires_both_stages_and_settling(self):
        self.align()
        self.observe(.3,angle=.2)
        self.assertEqual(self.stage.phase,'aligning')
        self.observe(.4,angle=.03)
        self.assertTrue(self.observe(.56,angle=.02))
        self.assertIs(self.stage.acquisition_command(self.command,(.15,.002,0.),self.target),self.command)

    def test_free_control_does_not_chase_marker(self):
        self.align();self.observe(.3,angle=0.);self.observe(.46,angle=0.)
        self.observe(.6,(.15,.08,0.),0.)
        self.assertEqual(self.stage.phase,'free')

    def test_new_target_and_mode_restart_positioning(self):
        self.align();self.target['lastSeen']=13.
        self.observe(.3,(.15,.08,0.))
        self.assertEqual(self.stage.phase,'positioning')
        self.stage.reset();self.assertIsNone(self.stage.target_key)

    def test_stale_state_cannot_satisfy_settling(self):
        self.observe(0.);self.stage.interrupt()
        self.assertFalse(self.observe(1.))
        self.assertEqual(self.stage.phase,'positioning')

    def test_rebase_held_clutch_has_no_handover_jump(self):
        clutch=Clutch();sample={'position_m':[0.,0.,0.],'buttons':0,'calibrated':True}
        axes=flower_axes(self.target['normal']);tip=(.15,.08,0.)
        clutch.step(sample,True,self.target,tip,axes);sample['buttons']=1
        clutch.step(sample,True,self.target,tip,axes)
        sample['position_m']=[.03,.01,-.02];arrived=(.15,.002,0.)
        clutch.rebase(sample,arrived,axes)
        command=clutch.step(sample,True,self.target,arrived,axes)
        self.assertEqual(command['planeTarget'],list(arrived));self.assertEqual(command['advance'],0.)


if __name__=='__main__':unittest.main()
