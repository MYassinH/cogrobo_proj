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
