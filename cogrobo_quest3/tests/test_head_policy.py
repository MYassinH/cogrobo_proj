import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'host'))
from head_policy import HeadPolicy


class HeadPolicyTests(unittest.TestCase):
    def setUp(self):
        self.p = HeadPolicy()
        self.p.mode = 'manual'
        self.p.mode_at = self.p.joints_at = 10
        self.p.limits_ready = True
        self.p.actual = [.2, -.3]
        self.recent = {100: 10}

    def packet(self, enabled, sequence=1, **overrides):
        return dict(type='head', enabled=enabled, tracked=True, sequence=sequence,
                    stateSequence=100, yaw=0., pitch=0., **overrides)

    def receive(self, packet, now=10):
        return self.p.receive(packet, now, True, self.recent)

    def arm(self):
        self.assertTrue(self.receive(self.packet(False)))
        self.assertTrue(self.receive(self.packet(True,2)))
        self.assertTrue(self.p.armed)

    def test_start_requires_release(self):
        self.assertFalse(self.receive(self.packet(True)))
        self.assertFalse(self.p.armed)

    def test_enable_latches_current_head_without_jump(self):
        self.arm()
        self.assertEqual(self.p.target, self.p.actual)

    def test_manual_only(self):
        for mode in ('assisted','autonomous','','garbage'):
            self.p.mode = mode
            self.receive(self.packet(False, self.p.sequence+1))
            self.assertFalse(self.receive(self.packet(True,self.p.sequence+1)))
            self.assertFalse(self.p.armed)

    def test_mode_switch_cancels_and_requires_new_release(self):
        self.arm()
        self.p.mode = 'assisted'
        self.p.update(10,True)
        self.assertFalse(self.p.armed)
        self.p.mode = 'manual'
        self.assertFalse(self.receive(self.packet(True,3)))
        self.assertTrue(self.receive(self.packet(False,4)))
        self.assertTrue(self.receive(self.packet(True,5)))

    def test_watchdog(self):
        self.arm()
        self.p.update(10.26,True)
        self.assertFalse(self.p.armed)
        self.assertTrue(self.p.must_release)

    def test_stale_mode_or_joints_disables(self):
        for field in ('mode_at','joints_at'):
            self.setUp(); self.arm()
            setattr(self.p,field,9)
            self.p.update(10,True)
            self.assertFalse(self.p.armed)

    def test_tracking_loss_disables(self):
        self.arm()
        packet = self.packet(True,3); packet['tracked'] = False
        self.assertFalse(self.receive(packet))
        self.assertFalse(self.p.armed)

    def test_replay_and_old_state_rejected(self):
        self.arm()
        self.assertFalse(self.receive(self.packet(True,2)))
        self.assertFalse(self.receive(self.packet(True,3),10.3))
        packet = self.packet(True,4); packet['stateSequence'] = 99
        self.assertFalse(self.receive(packet))

    def test_bad_types_and_nonfinite_angles_rejected(self):
        for value in (True, '0', None, math.nan, math.inf, 4.):
            packet = self.packet(False); packet['yaw'] = value
            self.assertFalse(self.receive(packet))

    def test_yaw_pitch_mapping_and_limits(self):
        self.arm()
        packet = self.packet(True,3); packet.update(yaw=.5,pitch=.2)
        self.receive(packet)
        self.assertAlmostEqual(self.p.target[0],-.3)
        self.assertAlmostEqual(self.p.target[1],-.5)
        packet.update(sequence=4,yaw=3.,pitch=-3.)
        self.receive(packet)
        self.assertEqual(self.p.target,[-1.,.45])

    def test_full_target_with_model_bounded_velocity(self):
        self.arm(); self.p.target = [1.,.4]
        target,duration=self.p.trajectory()
        self.assertEqual(target,[1.,.4])
        self.assertGreaterEqual(duration,.04)
        self.assertTrue(all(abs(t-a)/duration<=v+1e-9 for t,a,v in zip(target,self.p.actual,self.p.velocity)))

    def test_trajectory_respects_slower_joint_limit(self):
        self.arm();self.p.target=[1.,.4];self.p.velocity=[.4,.2]
        target,duration=self.p.trajectory()
        self.assertAlmostEqual(duration,3.5)

    def test_small_motion_has_short_response_horizon(self):
        self.arm(); self.p.target=[.21,-.29]
        target,duration=self.p.trajectory()
        self.assertEqual(target,self.p.target)
        self.assertEqual(duration,.04)

    def test_target_is_clamped_again_before_publishing(self):
        self.arm();self.p.target=[9.,-9.]
        target,duration=self.p.trajectory()
        self.assertEqual(target,[1.,-.75])

    def test_half_speed_following_with_slow_simulation_clock(self):
        # Model a position-trajectory controller preempted at 20 Hz, with the
        # simulation clock at 0.35x wall time. The former tiny-step plan failed
        # to follow this ordinary 29 degree/second head turn at half speed.
        self.arm(); origin=self.p.actual[:]; history=[]
        wall_step=.05; simulation_rate=.35; head_rate=.5
        for i in range(21):
            wall_time=i*wall_step
            self.p.target=[origin[0]+head_rate*wall_time,origin[1]+.25*wall_time]
            target,duration=self.p.trajectory()
            fraction=min(1.,simulation_rate*wall_step/duration)
            self.p.actual=[a+(t-a)*fraction for a,t in zip(self.p.actual,target)]
            history.append(self.p.actual[:])
        for axis,rate in enumerate((head_rate,.25)):
            observed=(history[-1][axis]-history[5][axis])/(15*wall_step)
            self.assertGreaterEqual(observed,rate*.5)

    def test_disconnect_requires_new_release(self):
        self.arm(); self.p.reset()
        self.assertFalse(self.receive(self.packet(True)))
        self.assertFalse(self.p.armed)

    def test_release_while_untracked_does_not_arm(self):
        packet=self.packet(False); packet['tracked']=False
        self.receive(packet)
        self.assertFalse(self.receive(self.packet(True,2)))


if __name__ == '__main__': unittest.main(verbosity=2)
