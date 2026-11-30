#!/usr/bin/env python3
"""Opt-in check: synthetic Quest input -> production bridge -> Gazebo head joints.

Requires the ordinary PC/Quest session already running, with no real headset
connected. Uses its live video, actual joint feedback and TF, never mocked ROS
state or direct joint commands. Run with --run to permit simulated head motion.
"""
import argparse
import json
import math
from pathlib import Path
import socket
import ssl
import threading
import time

import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time

ROOT = Path(__file__).resolve().parents[1]


def angle_between(a, b):
    dot = abs(sum(x*y for x, y in zip(a, b)))
    return 2*math.acos(min(1., max(0., dot)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='store_true')
    parser.add_argument('--startup-seconds', type=float, default=180.)
    args = parser.parse_args()
    if not args.run:
        parser.error('--run is required to move the simulated head')
    rclpy.init()
    node = rclpy.create_node('quest_head_simulation_check',
        parameter_overrides=[Parameter('use_sim_time', value=True)])
    feedback = {}; commands = []; latest = {}; videos = []
    lock = threading.RLock(); done = threading.Event(); client = None; reader = None
    buffer = Buffer(); listener = TransformListener(buffer, node)
    node.create_subscription(JointState, '/joint_states',
        lambda msg: feedback.update(dict(zip(msg.name, msg.position))), 10)
    node.create_subscription(JointTrajectory, '/head_controller/joint_trajectory',
        commands.append, 50)
    report = {'physical_headset_tested': False, 'input': 'synthetic Quest TLS packets',
              'robot_feedback': 'actual Gazebo /joint_states and TF', 'steps': []}
    seq = 0

    def state():
        with lock:
            return dict(latest)

    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.005)

    def read():
        pending = b''
        try:
            while not done.is_set():
                chunk = client.recv(65536)
                if not chunk:
                    break
                pending += chunk
                if len(pending) > 2097152:
                    raise ValueError('Oversized bridge packet')
                while b'\n' in pending:
                    line, pending = pending.split(b'\n', 1)
                    packet = json.loads(line)
                    with lock:
                        if packet.get('type') == 'video':
                            videos.append((time.monotonic(), packet['sequence']))
                        else:
                            latest.clear(); latest.update(packet)
        except (OSError, ValueError):
            pass

    def drive(enabled, seconds, yaw=0., pitch=0., tracked=True):
        nonlocal seq
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            seq += 1
            packet = dict(type='head', sequence=seq, stateSequence=state().get('sequence', -1),
                          enabled=enabled, tracked=tracked, yaw=yaw, pitch=pitch)
            client.sendall((json.dumps(packet)+'\n').encode())
            spin(.04)

    def pose():
        result = {'joints_rad': [feedback.get('head_1_joint'), feedback.get('head_2_joint')]}
        for key, frame in [('head_rotation', 'head_2_link'),
                           ('camera_rotation', 'head_front_camera_color_optical_frame')]:
            transform = buffer.lookup_transform('base_footprint', frame, Time()).transform
            q = transform.rotation
            result[key] = [q.x, q.y, q.z, q.w]
        return result

    try:
        pairing = Path.home()/'.config/cogrobo-quest3'
        config = json.loads((pairing/'quest-connection.json').read_text())
        context = ssl.create_default_context(cafile=str(pairing/'server.crt'))
        context.check_hostname = False
        client = context.wrap_socket(socket.create_connection((config['host'], config['port']), timeout=10),
                                     server_hostname='Cogrobo Quest bridge')
        client.settimeout(None)
        client.sendall((json.dumps({'token': config['token'], 'role': 'headset'})+'\n').encode())
        reader = threading.Thread(target=read, daemon=True); reader.start()
        end = time.monotonic()+args.startup_seconds
        while time.monotonic() < end:
            spin(.05)
            if (state().get('headControlAvailable') and all(k in feedback for k in ('head_1_joint','head_2_joint'))
                    and all(buffer.can_transform('base_footprint', frame, Time()) for frame in
                            ('head_2_link','head_front_camera_color_optical_frame'))):
                break
        assert state().get('headControlAvailable'), 'Manual head control never became available with live PC video'
        assert videos, 'No actual PC robot-eye video received'
        assert state().get('mode') == 'manual', 'Manual mode is required'
        drive(False, .25); drive(True, .25)
        assert state().get('headControlActive'), 'Fresh release/grip did not activate head output'
        origin = pose(); initial_feedback = dict(feedback); report['initial'] = origin
        for label, yaw, pitch in [('turn_right', .22, 0.), ('turn_left', -.22, 0.),
                                  ('look_down', 0., .12), ('look_up', 0., -.12), ('return', 0., 0.)]:
            expected = [max(-1., min(1., origin['joints_rad'][0]-yaw)),
                        max(-.75, min(.45, origin['joints_rad'][1]-pitch))]
            end = time.monotonic()+8.
            while time.monotonic() < end:
                drive(True, .12, yaw, pitch)
                measured = pose()
                if max(abs(a-b) for a,b in zip(measured['joints_rad'], expected)) < .015:
                    break
            result = dict(label=label, expected_joints_rad=expected, **measured)
            report['steps'].append(result)
            print('HEAD_STEP:', json.dumps(result), flush=True)
            assert state().get('headControlActive'), f'{label}: control dropped before the target was reached'
            assert max(abs(a-b) for a,b in zip(measured['joints_rad'], expected)) < .015, f'{label}: actual robot joints did not follow'
            if label != 'return':
                assert angle_between(origin['head_rotation'], measured['head_rotation']) > .07, f'{label}: robot head TF did not rotate'
                assert angle_between(origin['camera_rotation'], measured['camera_rotation']) > .07, f'{label}: robot camera TF did not rotate'
        drive(False, .25)
        assert not state().get('headControlActive'), 'Releasing grip left control active'
        # A real Quest keeps sending tracked, released-grip samples.
        released = pose(); drive(False, .35); held = pose()
        assert max(abs(a-b) for a,b in zip(released['joints_rad'],held['joints_rad'])) < .015, 'Head kept moving after release'
        drive(True, .2)
        assert state().get('headControlActive'), 'Explicit grip did not re-enable'
        drive(True, .2, tracked=False)
        assert not state().get('headControlActive'), 'Tracking loss left head output active'
        drive(False, .2); drive(True, .2)
        assert state().get('headControlActive'), 'Fresh release/grip did not recover after tracking loss'
        spin(.45)
        assert not state().get('headControlActive'), 'Missing-input watchdog did not stop output'
        assert commands and all(m.joint_names == ['head_1_joint','head_2_joint'] for m in commands), 'Unexpected commanded joints'
        arm_drift = max((abs(feedback[k]-v) for k,v in initial_feedback.items() if k.startswith('arm_') and k in feedback), default=0.)
        assert arm_drift < .01, 'Arm joints moved during a head-only test'
        report.update(passed=True, video_frames_received=len(videos),
                      head_trajectory_messages=len(commands), maximum_arm_joint_drift_rad=arm_drift,
                      release_stops=True, tracking_loss_stops=True, input_watchdog_stops=True)
    except Exception as error:
        report.update(passed=False, error=str(error))
    finally:
        if client:
            try: drive(False, .15)
            except OSError: pass
            done.set()
            try: client.shutdown(socket.SHUT_RDWR)
            except OSError: pass
            client.close()
        if reader: reader.join(timeout=2)
        (ROOT/'logs/quest-head-simulation-check.json').write_text(json.dumps(report, indent=2)+'\n')
        print('QUEST_HEAD_SIMULATION_RESULT:', json.dumps(report), flush=True)
        node.destroy_node(); rclpy.shutdown()
    if not report.get('passed'):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
