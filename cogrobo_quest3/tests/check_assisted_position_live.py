"""Verify actual pose traffic continues while a deactivated haptic plot stays frozen."""
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from telemetry.plot_session import owned
import rclpy
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node('verify_deactivated_assisted_position_plot')
poses = []
toggles = []


def receive(message):
    state = json.loads(message.data)
    if state.get('tipPosition'):
        poses.append(state['poseStamp'])


node.create_subscription(String, '/strawberry/flower_motion_state', receive, 10)
node.create_subscription(String, '/strawberry/touchx_status',
                         lambda m: toggles.append(json.loads(m.data)['engaged']), 10)
try:
    path = ROOT / 'logs/assisted-position-plot-status.json'
    initial = json.loads(path.read_text())
    assert initial['running'] and initial['haptic_managed'] and not initial['haptic_engaged']
    assert not initial['recording'] and initial['window_visible']
    csv_path = Path(initial['csv']) if initial['csv'] else None
    before = csv_path.read_bytes() if csv_path else None
    end = time.monotonic() + 6.
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.02)
    final = json.loads(path.read_text())
    assert len(set(poses)) >= 10, 'Actual robot pose traffic was not live'
    assert len(toggles) >= 10 and not any(toggles), 'Touch X was activated during this check'
    assert final['pid'] == owned() == initial['pid']
    assert not final['recording'] and final['samples'] == initial['samples']
    assert final['csv'] == initial['csv']
    if csv_path:
        assert csv_path.read_bytes() == before
    report = dict(passed=True, simulator_data=True, robot_commands_published=False,
                  haptic_commands_published=False, deactivated_plot_frozen=True,
                  actual_pose_samples=len(set(poses)), deactivated_status_samples=len(toggles),
                  plot_samples=final['samples'], window_visible=final['window_visible'])
    (ROOT / 'logs/assisted-position-phase-live-check.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
finally:
    node.destroy_node()
    rclpy.shutdown()
