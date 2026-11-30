"""Device centering must settle before allowing robot translation."""
import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'haptic'))
from handover import FixedHandover


class FixedHandoverTests(unittest.TestCase):
    def setUp(self):
        self.config={'version':1,'position_m':[-.02768,.01928,.02614]}
        self.h=FixedHandover(self.config)

    def test_different_initial_positions_keep_the_same_goal(self):
        for position in ([.1,0.,0.],[-.1,.1,.08],[0.,-.1,-.05]):
            self.h.reset();self.assertFalse(self.h.observe(position,[0.,0.,0.],1.))
            self.assertEqual(self.h.position,tuple(self.config['position_m']))

    def test_requires_measured_arrival_and_settling(self):
        p=self.config['position_m']
        self.assertFalse(self.h.observe(p,[0.,0.,0.],1.))
        self.assertFalse(self.h.observe(p,[0.,0.,0.],1.2))
        self.assertTrue(self.h.observe(p,[0.,0.,0.],1.31))
        self.assertTrue(self.h.just_completed)
        self.assertTrue(self.h.observe(p,[0.,0.,0.],1.4))
        self.assertFalse(self.h.just_completed)

    def test_crossing_the_point_quickly_is_not_settling(self):
        p=self.config['position_m']
        self.assertFalse(self.h.observe(p,[.1,0.,0.],1.))
        self.assertFalse(self.h.observe(p,[.1,0.,0.],1.5))
        self.assertFalse(self.h.observe(p,[0.,0.,0.],1.6))
        self.assertTrue(self.h.observe(p,[0.,0.,0.],1.91))

    def test_leaving_tolerance_restarts_settling(self):
        p=self.config['position_m'];away=[p[0]+.004,*p[1:]]
        self.h.observe(p,[0.,0.,0.],1.)
        self.h.observe(away,[0.,0.,0.],1.2)
        self.assertFalse(self.h.observe(p,[0.,0.,0.],1.4))
        self.assertFalse(self.h.observe(p,[0.,0.,0.],1.6))
        self.assertTrue(self.h.observe(p,[0.,0.,0.],1.71))

    def test_toggle_reset_requires_a_new_arrival(self):
        p=self.config['position_m'];self.h.observe(p,[0.,0.,0.],1.)
        self.assertTrue(self.h.observe(p,[0.,0.,0.],1.4));self.h.reset()
        self.assertFalse(self.h.complete)
        self.assertFalse(self.h.observe([0.,0.,0.],[0.,0.,0.],2.))

    def test_unreachable_or_held_position_times_out(self):
        self.h.observe([0.,0.,0.],[0.,0.,0.],1.)
        with self.assertRaisesRegex(ValueError,'not reached'):
            self.h.observe([0.,0.,0.],[0.,0.,0.],61.1)

    def test_missing_config_preserves_existing_adapters(self):
        h=FixedHandover();self.assertTrue(h.complete)
        self.assertTrue(h.observe([0.,0.,0.],[0.,0.,0.],1.))

    def test_free_motion_and_quick_strokes_never_restart_centering(self):
        p=self.config['position_m'];v=[0.,0.,0.]
        self.h.observe(p,v,1.)
        self.assertTrue(self.h.observe(p,v,1.4))
        for t,position in [(2.,[p[0],p[1],p[2]-.08]),
                           (2.1,[p[0]+.06,p[1]-.06,p[2]-.1]),
                           (3.,p),(4.,[p[0],p[1],p[2]-.08])]:
            self.assertTrue(self.h.observe(position,v,t))
            self.assertTrue(self.h.complete)
            self.assertFalse(self.h.just_completed)

    def test_invalid_or_nonfinite_position_is_rejected(self):
        for position in ([float('nan'),0.,0.],[.3,0.,0.],[0.,0.],[True,0.,0.]):
            with self.assertRaises(ValueError):FixedHandover({'version':1,'position_m':position})


if __name__=='__main__':unittest.main()
