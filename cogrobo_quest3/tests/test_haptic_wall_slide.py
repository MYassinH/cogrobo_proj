"""Boundary-triggered assistance preserves limits and a jump-free exit."""
import math,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'haptic'))
from wall_slide import CylinderWallSlide
from policy import Clutch,cylinder_command


class WallSlideTests(unittest.TestCase):
    def setUp(self):
        self.w=CylinderWallSlide(True)
        self.target={'id':1,'lastSeen':1.,'position':[0.,0.,0.],'normal':[0.,0.,1.]}
        self.limits={'line_tolerance':.025,'resistance_distance':.05,'contact_margin':.002}
        self.sample={'position_m':[.03,0.,0.],'velocity_m_s':[0.,0.,0.]}
        self.command={'planeTarget':[.03,0.,.1],'advance':0.,'speed':.06,'targetId':1,'targetLastSeen':1.}

    def apply(self,tip=(.024,0.,.1),angle=0.,command=None,sample=None):
        return self.w.apply(command or self.command,sample or self.sample,tip,self.target,self.limits,angle)

    def test_wall_contact_centres_and_requests_guarded_inward_motion(self):
        c=self.apply();self.assertTrue(self.w.active)
        self.assertEqual(c['planeTarget'],[0.,0.,.1])
        self.assertGreater(c['advance'],0.)
        self.assertAlmostEqual(c['advance']*c['speed'],.01)
        self.assertTrue(cylinder_command(c,self.target,.025)['cylinderConstraint'])

    def test_motion_inside_cylinder_is_unchanged(self):
        c=dict(self.command,planeTarget=[.01,0.,.1])
        self.assertIs(self.apply(command=c),c);self.assertFalse(self.w.active)

    def test_retreat_at_contact_has_priority(self):
        c=dict(self.command,advance=-.5)
        self.assertIs(self.apply(command=c),c);self.assertFalse(self.w.active)

    def test_unaligned_tool_does_not_start_sliding(self):
        self.apply(angle=.1);self.assertFalse(self.w.active)

    def test_pullback_stops_and_requires_leaving_wall(self):
        self.apply();self.sample['position_m'][2]=.003;self.apply()
        self.assertFalse(self.w.active);self.assertTrue(self.w.just_stopped)
        self.apply();self.assertFalse(self.w.active)
        self.apply(command=dict(self.command,planeTarget=[.01,0.,.1]))
        self.apply();self.assertTrue(self.w.active)

    def test_leaving_wall_stops_sliding(self):
        self.apply();self.apply(command=dict(self.command,planeTarget=[.02,0.,.1]))
        self.assertTrue(self.w.just_stopped);self.assertFalse(self.w.active)

    def test_reversed_or_rotated_device_frame_cancels_slide_in_mapped_retreat_direction(self):
        for axis in ((0.,0.,-1.),(-1.,0.,0.),(.6,0.,.8)):
            self.w.reset();sample={'position_m':[0.,0.,0.],'velocity_m_s':[0.,0.,0.]}
            args=(self.command,sample,(.024,0.,.1),self.target,self.limits,0.)
            self.w.apply(*args,retreat_axis=axis);self.assertTrue(self.w.active)
            sample['position_m']=[.003*a for a in axis]
            self.w.apply(*args,retreat_axis=axis)
            self.assertFalse(self.w.active);self.assertEqual(self.w.stop_kind,'retreat')

    def test_near_contact_stops_without_changing_margin(self):
        self.apply();self.apply(tip=(0.,0.,.0024))
        self.assertFalse(self.w.active);self.assertTrue(self.w.just_stopped)
        self.assertEqual(self.limits['contact_margin'],.002)

    def test_near_flower_request_never_exceeds_existing_input_envelope(self):
        c=self.apply(tip=(.024,0.,.004))
        self.assertGreater(c['advance'],0.);self.assertLessEqual(c['advance'],1.)
        self.assertEqual(c['speed'],.06)

    def test_axial_rebase_preserves_wall_pressure_and_prevents_reverse_goal(self):
        axes=((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))
        sample=dict(self.sample,buttons=0,calibrated=True,engaged=False)
        clutch=Clutch();clutch.step(sample,True,self.target,[0.,0.,.1],axes)
        sample['engaged']=True;sample['position_m']=[0.,0.,0.]
        clutch.step(sample,True,self.target,[0.,0.,.1],axes)
        sample['position_m']=[.03,0.,0.]
        clutch.shift_robot_axial(-.03,(0.,0.,1.))
        c=clutch.step(sample,True,self.target,[0.,0.,.07],axes)
        self.assertAlmostEqual(c['planeTarget'][0],.03)
        self.assertAlmostEqual(c['planeTarget'][2],.07)
        self.assertAlmostEqual(c['advance'],0.)
        clutch.rebase(sample,[0.,0.,.07],axes)
        c=clutch.step(sample,True,self.target,[0.,0.,.07],axes)
        self.assertEqual(c['planeTarget'],[0.,0.,.07])

    def test_wall_release_preserves_accumulated_forward_travel(self):
        axes=((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))
        sample={'position_m':[0.,0.,0.],'buttons':0,'calibrated':True,'engaged':False}
        clutch=Clutch(1.5);clutch.step(sample,True,self.target,[0.,0.,.15],axes)
        sample['engaged']=True;clutch.step(sample,True,self.target,[0.,0.,.15],axes)
        sample['position_m']=[.02,0.,-.04]
        clutch.shift_robot_axial(-.01,(0.,0.,1.))
        before=clutch.step(sample,True,self.target,[0.,0.,.14],axes)
        self.assertAlmostEqual(before['planeTarget'][2],.08)
        clutch.rebase_lateral(sample,[0.,0.,.14],axes,(0.,0.,1.))
        after=clutch.step(sample,True,self.target,[0.,0.,.14],axes)
        self.assertAlmostEqual(after['planeTarget'][2],.08)
        self.assertAlmostEqual(after['planeTarget'][0],0.)
        self.assertGreater(after['advance'],0.)
        sample['position_m'][2]-=.01
        after=clutch.step(sample,True,self.target,[0.,0.,.14],axes)
        self.assertAlmostEqual(after['planeTarget'][2],.065)

    def test_disabled_adapter_preserves_original_command(self):
        self.w.enabled=False;self.assertIs(self.apply(),self.command)


if __name__=='__main__':unittest.main()
