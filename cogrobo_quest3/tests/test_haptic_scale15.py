"""1.5x device travel must keep robot bounds and inverse feedback geometry."""
import math,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'haptic'))
from policy import Clutch,flower_axes,cylinder_command


class ScaleTests(unittest.TestCase):
    def setup_mapping(self,normal):
        self.c=Clutch(1.5,.06);self.axes=flower_axes(normal)
        self.target={'id':1,'lastSeen':1.,'position':[0.,0.,0.],'normal':list(normal)}
        self.tip=tuple(.15*n for n in normal)
        self.sample={'position_m':[0.,0.,0.],'calibrated':True,'buttons':0,'engaged':False}
        self.c.step(self.sample,True,self.target,self.tip,self.axes)
        self.sample['engaged']=True
        cmd=self.c.step(self.sample,True,self.target,self.tip,self.axes)
        self.assertEqual(cmd['planeTarget'],list(self.tip))

    def test_10mm_device_travel_requests_15mm_robot_travel_on_all_axes(self):
        for normal in ((1.,0.,0.),(0.,0.,1.),(.6,0.,.8)):
            for axis in range(3):
                self.setup_mapping(normal);self.sample['position_m'][axis]=.01
                cmd=self.c.step(self.sample,True,self.target,self.tip,self.axes)
                delta=[p-q for p,q in zip(cmd['planeTarget'],self.tip)]
                self.assertAlmostEqual(math.hypot(*delta),.015)
                for actual,expected in zip(delta,self.axes[axis]):self.assertAlmostEqual(actual,.015*expected)
                self.assertEqual(cmd['speed'],.06)

    def test_feedback_limits_still_represent_the_same_robot_geometry(self):
        self.setup_mapping((0.,0.,1.))
        limits={'line_tolerance':.025,'contact_margin':.002,'resistance_scale':.01,'resistance_distance':.05}
        g=self.c.geometry(self.target,self.tip,limits)
        for key,value in limits.items():self.assertAlmostEqual(g[key]*1.5,value)
        self.assertAlmostEqual(g['center'][2],-.1)

    def test_higher_gain_still_clamps_robot_goal_to_existing_cylinder(self):
        self.setup_mapping((0.,0.,1.));self.sample['position_m'][0]=.02
        cmd=self.c.step(self.sample,True,self.target,self.tip,self.axes)
        self.assertAlmostEqual(cmd['planeTarget'][0],.03)
        cmd=cylinder_command(cmd,self.target,.025)
        self.assertAlmostEqual(cmd['planeTarget'][0],.0235)
        self.assertTrue(cmd['cylinderConstraint'])

    def test_axial_and_full_rebase_are_still_jump_free(self):
        self.setup_mapping((0.,0.,1.));self.sample['position_m']=[.01,0.,-.03]
        tip=(0.,0.,.08);self.c.shift_robot_axial(-.07,(0.,0.,1.))
        cmd=self.c.step(self.sample,True,self.target,tip,self.axes)
        self.assertAlmostEqual(cmd['planeTarget'][2],.035)
        self.c.rebase(self.sample,tip,self.axes)
        self.assertEqual(self.c.step(self.sample,True,self.target,tip,self.axes)['planeTarget'],list(tip))

    def test_unsupported_gain_is_rejected(self):
        with self.assertRaises(ValueError):Clutch(1.51)


if __name__=='__main__':unittest.main()
