"""The new workspace is flower-sized, outward-facing and curved in every axis."""
import math,random,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'haptic'))
from workspace import (flower_radius,control_radius,entry_point,entry_ready,contains,
                       project,velocity_inside,command_inside,normalised)
from policy import Clutch,flower_axes


class HemisphereGeometryTests(unittest.TestCase):
    def target(self,normal=(0.,0.,1.),diameter=.04):
        return {'id':7,'lastSeen':12.,'position':[.2,-.1,.7],
                'normal':list(normal),'diameter':diameter}

    def test_diameter_is_twice_the_measured_flower_diameter(self):
        for diameter in (.012,.025,.04,.08):
            self.assertEqual(2*flower_radius(self.target(diameter=diameter)),2*diameter)

    def test_missing_or_invalid_diameter_is_not_replaced_with_a_fixed_size(self):
        for diameter in (None,True,0.,-.04,.3,float('nan'),float('inf')):
            with self.assertRaises(ValueError):flower_radius(self.target(diameter=diameter))

    def test_entry_is_strictly_inside_for_rotated_flowers_and_different_sizes(self):
        for normal in ((1.,0.,0.),(0.,1.,0.),(0.,0.,1.),(.6,0.,.8)):
            for diameter in (.012,.04,.08):
                t=self.target(normal,diameter);p=entry_point(t,.002)
                self.assertTrue(entry_ready(t,p,.002))
                self.assertLess(math.dist(p,t['position']),control_radius(diameter))
                self.assertGreater(sum((a-b)*n for a,b,n in zip(p,t['position'],normal)),.002)

    def test_front_rear_apex_and_equator_boundaries(self):
        c=(0.,0.,0.);n=(0.,0.,1.)
        self.assertTrue(contains((.03,0.,.01),c,n,.04,.002))
        self.assertFalse(contains((0.,0.,-.01),c,n,.04,.002))
        self.assertFalse(contains((0.,0.,.041),c,n,.04,.002))
        self.assertFalse(contains((.03,0.,.03),c,n,.04,.002))
        self.assertTrue(contains((0.,0.,.04),c,n,.04,.002))

    def test_projection_stays_in_the_curved_cap_and_above_the_flower_plane(self):
        rng=random.Random(23)
        for normal in ((0.,0.,1.),(1.,0.,0.),(.6,0.,.8)):
            c=(.2,-.1,.7)
            for _ in range(150):
                point=tuple(v+rng.uniform(-.15,.15) for v in c)
                p=project(point,c,normal,.0385,.002)
                self.assertTrue(contains(p,c,normal,.0385,.002,tolerance=1e-8))
                self.assertLess(math.dist(project(p,c,normal,.0385,.002),p),1e-8)

    def test_velocity_prediction_obeys_both_curved_wall_and_contact_plane(self):
        c=(0.,0.,0.);n=(0.,0.,1.);h=.25
        for tip in ((.03,0.,.02),(0.,0.,.038),(0.,0.,.0021)):
            for v in ((.06,0.,0.),(0.,0.,.06),(0.,0.,-.06)):
                safe=velocity_inside(tip,c,n,v,.04,.002,h)
                predicted=tuple(p+h*s for p,s in zip(tip,safe))
                self.assertTrue(contains(predicted,c,n,.0395,.002,tolerance=1e-8))

    def test_haptic_mapping_projects_the_spherical_goal_and_keeps_the_speed_limit(self):
        t=self.target();tip=entry_point(t,.002)
        command={'planeTarget':[.4,-.1,.8],'advance':-1.,'speed':.06}
        safe=command_inside(command,t,.002,tip)
        self.assertTrue(entry_ready(t,safe['planeTarget'],.002))
        self.assertTrue(safe['hemisphereConstraint']);self.assertFalse(safe['cylinderConstraint'])
        self.assertEqual(safe['speed'],.06)

    def test_inverse_feedback_geometry_keeps_1_5_gain_and_the_same_physical_boundary(self):
        t=self.target();tip=entry_point(t,.002);c=Clutch(1.5,.06);axes=flower_axes(t['normal'])
        sample={'position_m':[0.,0.,0.],'buttons':0,'engaged':False,'calibrated':True}
        c.step(sample,True,t,tip,axes);sample['engaged']=True;c.step(sample,True,t,tip,axes)
        limits={'line_tolerance':.025,'resistance_scale':.01,'resistance_distance':.05,
                'contact_margin':.002,'hemisphere_radius':.04}
        geometry=c.geometry(t,tip,limits)
        self.assertAlmostEqual(geometry['hemisphere_radius']*1.5,control_radius(.04))
        self.assertFalse(geometry['hard_cylinder'])
        self.assertAlmostEqual(geometry['contact_margin']*1.5,.002)

    def test_wall_sliding_demand_is_kept_when_already_inside_the_cap(self):
        t=self.target();tip=entry_point(t,.002)
        cmd={'planeTarget':list(tip),'advance':.5,'speed':.06}
        self.assertEqual(command_inside(cmd,t,.002,tip)['advance'],.5)


if __name__=='__main__':unittest.main()
