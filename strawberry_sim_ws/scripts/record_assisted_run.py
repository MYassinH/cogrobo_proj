#!/usr/bin/env python3
"""Record one manual assisted-control demonstration without moving the robot.

Start before enabling Assisted mode. Perform B alignment, cursor centring and
Z approach, then stop in Unity and press Ctrl+C here. No plots are generated.
"""

import argparse
from collections import Counter
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time


JSON_TOPICS = (
    "/strawberry/assisted_state", "/strawberry/assisted_input",
    "/strawberry/assisted_command", "/strawberry/flower_motion_state",
    "/strawberry/control_mode",
)
FIELDS = (
    "simulation_time_s", "wall_elapsed_s", "clock_segment", "input_phase", "active", "target_id",
    "distance_mm", "lateral_error_mm", "alignment_error_deg", "margin_mm",
    "line_tolerance_mm", "tip_x_m", "tip_y_m", "tip_z_m", "tip_drift_mm",
    "alignment_enabled", "mouse_active", "advance", "requested_speed_mps",
    "input_age_wall_s", "input_fresh", "approach_gain", "outward_gain",
    "stopping_reserve_mm", "requested_tip_vx_mps", "requested_tip_vy_mps",
    "requested_tip_vz_mps", "requested_tip_speed_mps", "command_kind",
    "servo_status", "posture_task_scale", "posture_applied_scale",
    "posture_joint_margin_rad", "posture_condition", "reason",
)


def number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def scaled(value, factor=1.):
    return float(value)*factor if number(value) else ""


def vector(value):
    return value if isinstance(value, list) and len(value) == 3 and all(map(number, value)) else None


class RunLog:
    """ROS-independent log writer, also used to check phase and unit conversion."""

    def __init__(self, directory):
        directory.mkdir(parents=True, exist_ok=False)
        self.directory = directory
        self.csv_file = (directory / "measurements.csv").open("w", newline="")
        self.raw_file = (directory / "events.jsonl").open("w")
        self.writer = csv.DictWriter(self.csv_file, fieldnames=FIELDS)
        self.writer.writeheader()
        self.csv_file.flush()
        self.started_wall = time.monotonic()
        self.latest = {}
        self.latest_wall = {}
        self.counts = Counter()
        self.samples = 0
        self.clock_segment = 0
        self.last_simulation_time = None
        self.origin = self.origin_target = None
        self.last_phase = None
        self.metadata = {
            "started_utc": datetime.now(timezone.utc).isoformat(),
            "description": "User-operated B alignment, cursor centring, Z approach and stop",
            "time_axis": "simulation_time_s is the ROS simulation clock at message receipt; wall_elapsed_s is monotonic recorder time",
            "geometry": "Distances and angles refer to the locked estimated flower, not sensed physical contact",
            "phase_labels": "Inferred from fresh operator input; alignment_hold includes B alignment and subsequent B-only holding",
            "tip_drift": "Relative to the first available tip position for each target; blank when no current position exists",
            "missing_values": "Empty CSV cells mean unavailable data; no old position/error is filled into a missing measurement",
            "clock_resets": "Raw events retain all clock segments; CSV records only after a valid simulation clock and must be split at resets",
            "plots_generated": False,
        }
        self.save_metadata()

    def save_metadata(self):
        data = dict(self.metadata, samples=self.samples, message_counts=dict(self.counts))
        (self.directory / "metadata.json").write_text(json.dumps(data, indent=2)+"\n")

    def receive(self, topic, data, simulation_time, wall_time):
        self.counts[topic] += 1
        if self.last_simulation_time is not None and simulation_time < self.last_simulation_time:
            self.clock_segment += 1
            self.origin = None
        self.last_simulation_time = simulation_time
        event = dict(topic=topic, simulation_time_s=simulation_time,
                     wall_elapsed_s=wall_time-self.started_wall,
                     clock_segment=self.clock_segment, data=data)
        self.raw_file.write(json.dumps(event, allow_nan=False)+"\n")
        self.raw_file.flush()
        self.latest[topic], self.latest_wall[topic] = data, wall_time
        if topic != "/strawberry/assisted_state" or not isinstance(data, dict) or simulation_time <= 0.:
            return

        state = data
        operator = self.latest.get("/strawberry/assisted_input", {})
        input_age = wall_time-operator.get("receivedAt", -1e20) if number(operator.get("receivedAt")) else None
        fresh = input_age is not None and -.05 <= input_age <= .20
        enabled = fresh and operator.get("enabled") is True
        advance = operator.get("advance", 0.) if enabled else 0.
        mouse = enabled and operator.get("mouseActive") is True
        align = enabled and operator.get("alignNormal") is True
        phase = ("approach" if number(advance) and advance > 0. else
                 "retreat" if number(advance) and advance < 0. else
                 "cursor" if mouse else "alignment_hold" if align else "idle_or_stopped")
        if phase != self.last_phase:
            print(f"{simulation_time:.2f} sim s: {phase}", flush=True)
            self.last_phase = phase

        tip = vector(state.get("tipPosition"))
        target_id = state.get("targetId", "")
        motion = self.latest.get("/strawberry/flower_motion_state", {})
        target = motion.get("target") or {}
        motion_age = wall_time-self.latest_wall.get("/strawberry/flower_motion_state", -1e20)
        center, normal = vector(target.get("position")), vector(target.get("normal"))
        distance, lateral = state.get("distance"), state.get("lateralError")
        # Active diagnostics omit distance/error after release. Recover geometry
        # only from the CURRENT reported tip and a recent, matching locked target.
        if tip and motion_age <= .5 and target_id == target.get("id") and target.get("locked") and center and normal:
            length = math.sqrt(sum(v*v for v in normal))
            if length > 1e-8:
                normal = [v/length for v in normal]
                delta = [p-c for p, c in zip(tip, center)]
                axial = sum(d*n for d, n in zip(delta, normal))
                if not number(distance):
                    distance = axial
                if not number(lateral):
                    lateral = math.sqrt(sum((d-axial*n)**2 for d, n in zip(delta, normal)))
        drift = ""
        if tip:
            if self.origin is None or target_id != self.origin_target:
                self.origin, self.origin_target = tip[:], target_id
            drift = math.dist(tip, self.origin)*1000.
        velocity = vector(state.get("tipVelocity"))
        command = self.latest.get("/strawberry/assisted_command", {})
        command_age = wall_time-self.latest_wall.get("/strawberry/assisted_command", -1e20)
        status_age = wall_time-self.latest_wall.get("/strawberry/servo_status", -1e20)
        row = dict(simulation_time_s=simulation_time, wall_elapsed_s=wall_time-self.started_wall,
            clock_segment=self.clock_segment, input_phase=phase, active=state.get("active", False), target_id=target_id,
            distance_mm=scaled(distance, 1000.), lateral_error_mm=scaled(lateral, 1000.),
            alignment_error_deg=scaled(state.get("alignmentDegrees")),
            margin_mm=scaled(state.get("approachClearance"), 1000.),
            line_tolerance_mm=scaled(state.get("lineTolerance"), 1000.),
            tip_x_m=tip[0] if tip else "", tip_y_m=tip[1] if tip else "", tip_z_m=tip[2] if tip else "",
            tip_drift_mm=drift, alignment_enabled=align, mouse_active=mouse,
            advance=advance, requested_speed_mps=scaled(operator.get("speed")) if fresh else "",
            input_age_wall_s=scaled(input_age), input_fresh=fresh,
            approach_gain=scaled(state.get("approachGain")), outward_gain=scaled(state.get("awayGain")),
            stopping_reserve_mm=scaled(state.get("stoppingReserve"), 1000.),
            requested_tip_vx_mps=velocity[0] if velocity else "",
            requested_tip_vy_mps=velocity[1] if velocity else "",
            requested_tip_vz_mps=velocity[2] if velocity else "",
            requested_tip_speed_mps=math.sqrt(sum(v*v for v in velocity)) if velocity else "",
            command_kind=command.get("kind", "") if command_age <= .2 else "",
            servo_status=self.latest.get("/strawberry/servo_status", "") if status_age <= 1. else "",
            posture_task_scale=scaled(state.get("postureTaskScale")),
            posture_applied_scale=scaled(state.get("postureAppliedScale")),
            posture_joint_margin_rad=scaled(state.get("postureJointMargin")),
            posture_condition=scaled(state.get("postureTaskCondition")), reason=state.get("reason", ""))
        self.writer.writerow(row)
        self.csv_file.flush()
        self.samples += 1

    def close(self):
        self.metadata["finished_utc"] = datetime.now(timezone.utc).isoformat()
        self.metadata["clock_segments"] = self.clock_segment+1
        self.save_metadata()
        self.csv_file.close()
        self.raw_file.close()
        print(f"Saved {self.samples} measurement rows in {self.directory.resolve()}\nNo plots generated.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, help="New output directory (must not already exist)")
    args = parser.parse_args()
    directory = args.output_dir or Path("run") / f"assisted-run-{datetime.now():%Y%m%d-%H%M%S}"
    if directory.exists():
        parser.error(f"Output directory already exists: {directory}")

    import rclpy
    from control_msgs.msg import JointJog
    from geometry_msgs.msg import TwistStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Int8, String

    rclpy.init(args=[])
    node = Node("assisted_run_recorder", parameter_overrides=[Parameter("use_sim_time", value=True)])
    log = None
    try:
        log = RunLog(directory)

        def receiver(topic, is_json=False):
            def callback(message):
                if is_json:
                    try:
                        data = json.loads(message.data)
                    except (ValueError, TypeError):
                        data = {"unparsed": message.data}
                elif isinstance(message, Int8):
                    data = int(message.data)
                else:
                    data = message_to_ordereddict(message)
                # Standard ROS numeric messages may contain NaN (e.g. effort).
                # Convert those to JSON null without changing measured values.
                def clean(value):
                    if isinstance(value, dict):
                        return {k: clean(v) for k, v in value.items()}
                    if isinstance(value, (list, tuple)):
                        return [clean(v) for v in value]
                    return None if isinstance(value, float) and not math.isfinite(value) else value
                log.receive(topic, clean(data), node.get_clock().now().nanoseconds/1e9, time.monotonic())
            return callback

        for topic in JSON_TOPICS:
            node.create_subscription(String, topic, receiver(topic, True), 100)
        for topic, kind, qos in (
            ("/strawberry/servo_status", Int8, 100),
            ("/joint_states", JointState, qos_profile_sensor_data),
            ("/strawberry/servo_twist", TwistStamped, 100),
            ("/strawberry/servo_joint_jog", JointJog, 100),
        ):
            node.create_subscription(kind, topic, receiver(topic), qos)
        print(f"Recording to {directory.resolve()}\nPerform B alignment, cursor centring, then Z approach.\nStop in Unity, wait briefly, then Ctrl+C here. No robot commands are sent.", flush=True)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    finally:
        if log:
            log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
