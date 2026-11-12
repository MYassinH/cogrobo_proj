"""Verify that switching control sources cannot replay stale arm commands."""

import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

from geometry_msgs.msg import TwistStamped
from rclpy.clock import Clock
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

path = Path(__file__).resolve().parents[1] / "scripts/ee_command_gate.py"
sys.path.insert(0,str(path.parent))
from flower_assistance import ModeSwitch
spec = importlib.util.spec_from_file_location("ee_command_gate_test", path)
gate_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gate_module)


def twist(speed):
    message = TwistStamped()
    message.header.frame_id = "base_link"
    message.twist.linear.x = speed
    return message


class FlowerGateTest(unittest.TestCase):
    def setUp(self):
        self.gate = object.__new__(gate_module.CommandGate)
        self.gate.publisher = Mock()
        self.gate.joint_publisher=Mock()
        self.gate.assisted_atomic=None;self.gate.assisted_atomic_seen=False;self.gate.atomic_generated=-1.
        self.gate.output_route='twist';self.gate.route_quiet=0
        self.gate.ready_publisher = Mock()
        self.gate.mode_publisher = Mock()
        self.gate.control_mode_publisher = Mock()
        self.gate.mode_switch = ModeSwitch()
        self.gate.servo_ready = True
        self.gate.trajectory_active = False
        self.gate.last_twist = None
        self.gate.last_twist_at = 0.0
        self.gate.clutch = False
        self.gate.last_clutch_at = 0.0
        self.gate.flower_twist = None
        self.gate.flower_twist_at = 0.0
        self.gate.flower_clutch = False
        self.gate.flower_clutch_at = 0.0
        self.gate.flower_enabled = False
        self.gate.halt_remaining = 0

    def tick(self):
        with patch.object(gate_module.CommandGate, "get_clock", return_value=Clock()):
            self.gate.publish_command()

    def last_speed(self):
        return self.gate.publisher.publish.call_args.args[0].twist.linear.x

    def set_mode(self, enabled):
        response = self.gate.set_flower_control(
            SetBool.Request(data=enabled), SetBool.Response())
        self.assertTrue(response.success)

    def test_hand_and_flower_inputs_are_exclusive_and_reset_on_switch(self):
        self.gate.on_twist(twist(0.04))
        self.gate.on_clutch(Bool(data=True))
        self.tick()
        self.assertAlmostEqual(self.last_speed(), 0.04)

        self.set_mode(True)
        self.tick()
        self.assertEqual(self.last_speed(), 0.0)
        self.gate.on_twist(twist(0.05))
        self.gate.on_clutch(Bool(data=True))
        self.tick()
        self.assertEqual(self.last_speed(), 0.0)
        self.gate.on_flower_twist(twist(0.02))
        self.gate.on_flower_clutch(Bool(data=True))
        self.tick()
        self.assertAlmostEqual(self.last_speed(), 0.02)

        self.set_mode(False)
        self.tick()
        self.assertEqual(self.last_speed(), 0.0)
        self.gate.on_twist(twist(0.03))
        self.gate.on_clutch(Bool(data=True))
        self.tick()
        self.assertAlmostEqual(self.last_speed(), 0.03)


if __name__ == "__main__":
    unittest.main()


def test_atomic_joint_route_clears_twist_and_cannot_replay_legacy_input():
    import json,time
    from std_msgs.msg import String
    case=FlowerGateTest();case.setUp();gate=case.gate
    gate.mode_switch.mode='assisted';gate.assisted_twist=None;gate.assisted_twist_at=gate.assisted_clutch_at=0.;gate.assisted_clutch=False
    now=time.monotonic()
    packet=dict(enabled=True,kind='joint',values=[.1]*7,receivedAt=now,generatedAt=now)
    gate.on_assisted_atomic(String(data=json.dumps(packet)))
    case.tick();assert list(gate.joint_publisher.publish.call_args.args[0].velocities)==[0.]*7
    case.tick();case.tick()
    assert list(gate.joint_publisher.publish.call_args.args[0].velocities)==[.1]*7
    assert case.last_speed()==0.
    # Even fresh legacy twists cannot override an expired atomic source.
    gate.on_assisted_twist(twist(.08));gate.on_assisted_clutch(Bool(data=True))
    gate.assisted_atomic['receivedAt']-=1.;case.tick()
    assert list(gate.joint_publisher.publish.call_args.args[0].velocities)==[0.]*7
    assert case.last_speed()==0.


def test_atomic_route_handover_stops_both_sources_before_new_twist():
    import json,time
    from std_msgs.msg import String
    case=FlowerGateTest();case.setUp();gate=case.gate
    gate.mode_switch.mode='assisted';gate.assisted_twist=None;gate.assisted_twist_at=gate.assisted_clutch_at=0.;gate.assisted_clutch=False
    now=time.monotonic();packet=dict(enabled=True,kind='joint',values=[.1]*7,receivedAt=now,generatedAt=now)
    gate.on_assisted_atomic(String(data=json.dumps(packet)))
    case.tick();case.tick();case.tick()
    now=time.monotonic();packet.update(kind='twist',values=[.03,0.,0.,0.,0.,0.],receivedAt=now,generatedAt=now)
    gate.on_assisted_atomic(String(data=json.dumps(packet)));case.tick()
    assert list(gate.joint_publisher.publish.call_args.args[0].velocities)==[0.]*7 and case.last_speed()==0.
    case.tick();case.tick()
    assert list(gate.joint_publisher.publish.call_args.args[0].velocities)==[0.]*7
    assert case.last_speed()==.03
