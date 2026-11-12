"""Run in an isolated ROS_DOMAIN_ID; never commands the active greenhouse."""
import importlib.util
import json
import math
import os
from pathlib import Path
import socket
import sys
import time
import unittest

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int32, String
from unittest.mock import Mock
from strawberry_vision_msgs.msg import FlowerDetection, FlowerDetectionArray

path = Path(__file__).resolve().parents[1] / 'scripts/vr_state_bridge.py'
sys.path.insert(0,str(path.parent))
spec = importlib.util.spec_from_file_location('vr_state_bridge_test', path)
bridge_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge_module)

@unittest.skipUnless(os.environ.get('ROS_DOMAIN_ID') == '91', 'Live ROS tests require ROS_DOMAIN_ID=91')
class ControlTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.bridge = bridge_module.VrStateBridge(('127.0.0.1', 15049), 20, control_port=0)
        cls.monitor = rclpy.create_node('unity_control_test_monitor')
        cls.base, cls.clutch = [], []
        cls.selections = []
        cls.assisted_inputs,cls.mode_requests=[],[]
        cls.monitor.create_subscription(Twist, '/key_vel', cls.base.append, 10)
        cls.monitor.create_subscription(Bool, '/strawberry/hand_clutch', cls.clutch.append, 10)
        cls.monitor.create_subscription(Int32, '/flower_vision/select_id', cls.selections.append, 10)
        cls.monitor.create_subscription(String, '/strawberry/assisted_input', lambda m:cls.assisted_inputs.append(json.loads(m.data)),10)
        cls.monitor.create_subscription(String, '/strawberry/control_mode_request', lambda m:cls.mode_requests.append(m.data),10)
        cls.output = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        cls.endpoint = cls.bridge.commands.getsockname()
        cls.sequence = 0
        cls.spin(.6)

    @classmethod
    def spin(cls, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(cls.bridge, timeout_sec=.005)
            rclpy.spin_once(cls.monitor, timeout_sec=.005)

    def packet(self, **values):
        ControlTest.sequence += 1
        p = dict(version=1, session='test', sequence=self.sequence, enabled=True,
                 baseLinear=.08, baseAngular=0., toolLinear=[0.,0.,0.], toolAngular=[0.,0.,0.])
        p.update(values)
        return p

    def test_control_and_timeout(self):
        b=self.bridge
        self.output.sendto(json.dumps(self.packet(baseLinear=99., baseAngular=-99.,
            toolLinear=[3.,4.,0.], toolAngular=[0.,0.,20.])).encode(), self.endpoint)
        b.poll_commands();self.spin(.1)
        self.assertAlmostEqual(self.base[-1].linear.x,.2)
        self.assertAlmostEqual(self.base[-1].angular.z,-.6)
        self.assertTrue(self.clutch[-1].data)
        self.assertAlmostEqual(math.sqrt(sum(v*v for v in b.command[2])),.15)
        self.assertAlmostEqual(b.command[3][2],.6)
        self.spin(.15);b.poll_commands();self.spin(.1)
        self.assertEqual(self.base[-1].linear.x,0.)
        self.assertFalse(self.clutch[-1].data)
        self.assertIsNone(b.command)

    def test_order_source_validation_and_release(self):
        b=self.bridge
        p=self.packet();b.accept_command(p,('127.0.0.1',1234),time.monotonic())
        last=b.command_sequence
        b.accept_command(self.packet(sequence=last-1,baseLinear=-.1),('127.0.0.1',1234),time.monotonic())
        self.assertEqual(b.command_sequence,last)
        b.accept_command(self.packet(session='other'),('127.0.0.1',1235),time.monotonic())
        self.assertEqual(b.command_sequence,last)
        b.accept_command(self.packet(toolLinear=[float('nan'),0.,0.]),('127.0.0.1',1234),time.monotonic())
        self.assertEqual(b.command_sequence,last)
        b.accept_command(self.packet(enabled=False),('127.0.0.1',1234),time.monotonic())
        self.assertIsNone(b.command)

    def test_selection_is_forwarded_without_enabling_motion_and_replays_are_ignored(self):
        b = self.bridge
        b.stop_controls()
        flower = FlowerDetection(id=7)
        b.flowers = FlowerDetectionArray(flowers=[flower])
        b.flowers_received_at = time.monotonic()
        count = len(self.selections)
        packet = self.packet(selectFlower=True, flowerId=7, enabled=True)
        b.accept_command(packet, ('127.0.0.1', 1234), time.monotonic())
        self.spin(.1)
        self.assertEqual(len(self.selections), count + 1)
        self.assertEqual(self.selections[-1].data, 7)
        self.assertIsNone(b.command)
        b.accept_command(packet, ('127.0.0.1', 1234), time.monotonic())
        b.accept_command(self.packet(selectFlower=True, flowerId=99), ('127.0.0.1', 1234), time.monotonic())
        self.spin(.1)
        self.assertEqual(len(self.selections), count + 1)
        b.accept_command(self.packet(selectFlower=True, flowerId=-1, enabled=False), ('127.0.0.1', 1234), time.monotonic())
        self.spin(.1)
        self.assertEqual(self.selections[-1].data, -1)

    def test_stale_vision_stream_clears_selected_target_in_unity_packet(self):
        b = self.bridge
        b.flowers = FlowerDetectionArray(flowers=[FlowerDetection(id=7)])
        b.selected_flower_id = 7
        b.flowers_received_at = time.monotonic() - 1
        packet = b.flower_state()
        self.assertFalse(packet['flowersFresh'])
        self.assertEqual(packet['flowers'], [])
        self.assertEqual(packet['selectedFlowerId'], -1)

    def test_planned_motion_blocks_manual_commands_and_streams_frozen_target(self):
        b = self.bridge
        b.stop_controls()
        frozen = {'id':7,'position':[.1,1.3,.69],'normal':[0.,0.,1.],
                  'standoff':[.1,1.3,.84],'lastSeen':10.,'locked':True}
        state = {'phase':'aligning','reason':'Aligning at stand-off','trajectoryActive':True,
                 'enabled':True,'target':frozen,'tipPosition':[.1,1.3,.84]}
        b.on_motion(String(data=json.dumps(state)))
        b.accept_command(self.packet(), ('127.0.0.1',1234), time.monotonic())
        self.assertIsNone(b.command)
        b.flowers_received_at = time.monotonic()-1
        self.assertEqual(b.flower_state()['motion']['target'], frozen)
        b.on_motion(String(data=json.dumps(dict(state,trajectoryActive=False))))
        b.accept_command(self.packet(), ('127.0.0.1',1234), time.monotonic())
        self.assertIsNotNone(b.command)
        b.stop_controls()
        b.motion = None

    def test_stop_approach_packet_calls_disable_without_enabling_manual_motion(self):
        b = self.bridge
        b.stop_controls()
        client = b.stop_flower_control
        try:
            b.stop_flower_control = Mock()
            b.stop_flower_control.service_is_ready.return_value = True
            b.accept_command(self.packet(stopFlowerApproach=True), ('127.0.0.1',1234), time.monotonic())
            self.assertIsNone(b.command)
            self.assertFalse(b.stop_flower_control.call_async.call_args.args[0].data)
        finally:
            b.stop_flower_control = client

    def test_assisted_packets_use_separate_source_and_release_on_timeout(self):
        b=self.bridge; b.stop_controls()
        try:
            b.on_control_mode(String(data=json.dumps({'mode':'assisted','pending':''})))
            p=self.packet(assisted=True,targetId=7,targetLastSeen=10.,planeTarget=[.1,1.3,.8],advance=1.,speed=.06,
                          alignNormal=True,mouseActive=False)
            b.accept_command(p,('127.0.0.1',1234),time.monotonic())
            b.next_command=0.; b.poll_commands(); self.spin(.1)
            self.assertIsNone(b.command)
            self.assertTrue(self.assisted_inputs[-1]['enabled'])
            self.assertEqual(self.assisted_inputs[-1]['advance'],1.)
            self.assertTrue(self.assisted_inputs[-1]['alignNormal'])
            self.assertFalse(self.assisted_inputs[-1]['mouseActive'])
            self.spin(.15); b.poll_commands(); self.spin(.1)
            self.assertFalse(self.assisted_inputs[-1]['enabled'])
        finally:
            b.on_control_mode(String(data=json.dumps({'mode':'manual','pending':''})))

    def test_assisted_alignment_flags_require_booleans_and_default_to_off(self):
        b=self.bridge;b.stop_controls()
        try:
            b.on_control_mode(String(data=json.dumps({'mode':'assisted','pending':''})))
            fields=dict(assisted=True,targetId=7,targetLastSeen=10.,planeTarget=[.1,1.3,.8],advance=0.,speed=.06)
            for key in ('alignNormal','mouseActive'):
                b.accept_command(self.packet(**fields,**{key:1}),('127.0.0.1',1234),time.monotonic())
                self.assertIsNone(b.assisted_command)
            b.accept_command(self.packet(**fields),('127.0.0.1',1234),time.monotonic())
            self.assertFalse(b.assisted_command['alignNormal'])
        finally:
            b.stop_controls();b.on_control_mode(String(data=json.dumps({'mode':'manual','pending':''})))

    def test_mode_selection_never_starts_automatic_motion(self):
        b=self.bridge; b.stop_controls(); client=b.stop_flower_control
        try:
            b.stop_flower_control=Mock(); b.stop_flower_control.service_is_ready.return_value=True
            b.accept_command(self.packet(requestMode='autonomous'),('127.0.0.1',1234),time.monotonic())
            self.spin(.1)
            self.assertEqual(self.mode_requests[-1],'autonomous')
            b.stop_flower_control.call_async.assert_not_called()
            self.assertIsNone(b.command)
            b.on_control_mode(String(data=json.dumps({'mode':'autonomous','pending':''})))
            b.accept_command(self.packet(startFlowerApproach=True),('127.0.0.1',1234),time.monotonic())
            self.assertTrue(b.stop_flower_control.call_async.call_args.args[0].data)
        finally:
            b.stop_flower_control=client
            b.on_control_mode(String(data=json.dumps({'mode':'manual','pending':''})))

    @classmethod
    def tearDownClass(cls):
        cls.bridge.stop_controls();cls.bridge.commands.close();cls.bridge.socket.close()
        cls.bridge.destroy_node();cls.monitor.destroy_node();cls.output.close();rclpy.shutdown()

if __name__ == '__main__':
    import os
    if os.environ.get('ROS_DOMAIN_ID') != '91':
        raise SystemExit('Run with ROS_DOMAIN_ID=91 to isolate this motion-command test.')
    unittest.main()
