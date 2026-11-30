"""Exercise the real plotting process with isolated, synthetic ROS telemetry."""
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

if os.environ.get('ROS_DOMAIN_ID') != '123':
    raise SystemExit('This check requires isolated ROS_DOMAIN_ID=123.')

import rclpy
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'logs/position-target-ros-check'
OUTPUT.mkdir(exist_ok=True)
rclpy.init()
node = rclpy.create_node('isolated_position_plot_fixture')
mode_pub = node.create_publisher(String, '/strawberry/control_mode', 10)
motion_pub = node.create_publisher(String, '/strawberry/flower_motion_state', 10)
haptic_pub = node.create_publisher(String, '/strawberry/touchx_status', 10)
status = OUTPUT / 'status.json'
log = (OUTPUT / 'process.log').open('w')
child = subprocess.Popen([sys.executable, str(ROOT / 'telemetry/assisted_positions.py'),
                          '--headless', '--output', str(OUTPUT), '--status-file', str(status)],
                         stdout=log, stderr=subprocess.STDOUT)


def send(mode, duration, origin, engaged=False, phase='positioning', active=False, motion_phase=None):
    end = time.monotonic() + duration
    i = 0
    while time.monotonic() < end:
        stamp = origin + i * .05
        mode_pub.publish(String(data=json.dumps({'mode': mode, 'pending': ''})))
        haptic_pub.publish(String(data=json.dumps({'engaged': engaged, 'active': active,
                                                  'button': False, 'guidance_phase': phase})))
        actual_phase = motion_phase or ('prepared' if phase in ('free', 'centering') else 'positioning')
        state = dict(stamp=stamp + .01, poseStamp=stamp, tipPosition=[stamp, -2 * stamp, 3 * stamp],
                     session='isolated-plot-check', tipFrame='flower_contact_tip',
                     workspace={'shape': 'hemisphere', 'targetId': 42, 'entry': [.4, -.5, .6]},
                     target={'id': 42}, phase=actual_phase, hapticPrepared=actual_phase=='prepared')
        motion_pub.publish(String(data=json.dumps(state)))
        rclpy.spin_once(node, timeout_sec=.01)
        time.sleep(.04)
        i += 1


def wait_status(predicate, timeout=8.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        current = json.loads(status.read_text())
        if current.get('pid') == child.pid and predicate(current):
            return current
        rclpy.spin_once(node, timeout_sec=.02)
        time.sleep(.02)
    raise AssertionError(f'Plot status did not reach expected state: {current}')


try:
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        if child.poll() is not None:
            raise RuntimeError('Plot process exited; see ' + str(OUTPUT / 'process.log'))
        if status.exists() and json.loads(status.read_text()).get('pid') == child.pid:
            break
        time.sleep(.1)
    else:
        raise RuntimeError('Plot did not become ready')
    send('manual', 1.5, 10.)
    send('assisted', .7, 15.)
    assert not json.loads(status.read_text())['recording']
    send('assisted', .7, 20., True, 'positioning', False, 'planning_positioning')
    send('assisted', .8, 20.8, True, 'positioning', True, 'positioning')
    send('assisted', .6, 22., True, 'centering', False)
    send('assisted', 1., 23., True, 'free', True)
    send('assisted', 1.2, 24., False)
    # PNG export may finish after the off-message burst under simulator load.
    stopped = wait_status(lambda d: not d['recording'] and d['end_reason'] == 'haptic_deactivated')
    first_csv = Path(stopped['csv'])
    frozen = first_csv.read_bytes()
    send('assisted', 1.2, 26., False)
    assert first_csv.read_bytes() == frozen
    send('assisted', 1., 30., True, 'positioning')
    send('assisted', .8, 31., True, 'free', True)
    send('autonomous', 1., 33.)
    send('assisted', 1., 40., True)
    # A simulation-clock reset within Assisted must start a new chart/CSV.
    send('assisted', 1.5, 1., True)
    child.send_signal(signal.SIGTERM)
    assert child.wait(10) == 0
    files = json.loads(status.read_text())['completed']
    assert len(files) == 4, files
    recordings = []
    for name in files:
        path = Path(name)
        with path.open() as f:
            rows = list(csv.DictReader(f))
        assert len(rows) >= 8
        assert float(rows[0]['time_s']) == 0.
        for row in rows:
            stamp = float(row['sim_time_s'])
            assert float(row['x_m']) == stamp
            assert float(row['y_m']) == -2 * stamp
            assert float(row['z_m']) == 3 * stamp
        assert all(float(b['time_s']) > float(a['time_s']) for a, b in zip(rows, rows[1:]))
        assert path.with_suffix('.png').read_bytes()[:8] == b'\x89PNG\r\n\x1a\n'
        metadata = json.loads(path.with_suffix('.json').read_text())
        assert metadata['automatic_target_m'] == [.4, -.5, .6]
        assert metadata['automatic_target_source'] == 'workspace.entry'
        phases = [s['phase'] for s in metadata['phase_segments']]
        prepared = [r for r in rows if r['phase']=='prepared']
        if prepared:
            expected_end = float(prepared[0]['time_s'])
            assert abs(metadata['automatic_end_s']-expected_end)<1e-9
        recordings.append({'csv': name, 'samples': len(rows), 'first_sim_time': float(rows[0]['sim_time_s']),
                           'phases': phases, 'end_reason': metadata['end_reason'],
                           'automatic_end_s': metadata['automatic_end_s']})
    assert [int(r['first_sim_time']) for r in recordings] == [20, 30, 40, 1]
    assert recordings[0]['phases'] == ['waiting', 'automatic', 'waiting', 'haptic']
    # Separate topics may report completion just before free control arrives.
    assert [p for p in recordings[1]['phases'] if p != 'waiting'] == ['automatic', 'haptic']
    assert recordings[0]['end_reason'] == 'haptic_deactivated'
    result = dict(passed=True, isolated_ros_domain=123, physical_hardware_accessed=False,
                  robot_commands_published=False, recordings=recordings,
                  pngs_exported=4, toggle_off_freezes_csv=True, toggle_on_creates_new_run=True,
                  phase_shading_exported=True, final_status=json.loads(status.read_text()))
    result.update(waiting_shaded_separately=True, approach_target_xyz_verified=[.4, -.5, .6])
    (ROOT / 'logs/assisted-position-target-ros-check.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
finally:
    if child.poll() is None:
        child.terminate()
        child.wait(10)
    log.close()
    node.destroy_node()
    rclpy.shutdown()
