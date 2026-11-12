#!/usr/bin/env python3
"""Passively record assisted axial distance; save CSV and a PNG/PDF plot.

Run beside the normal simulation, perform the approach in Unity, then Ctrl+C.
No robot commands are published. Plot time is ROS simulation time at receipt.
"""

import argparse
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import tempfile


FIELDS = ("simulation_time_s", "elapsed_time_s", "distance_mm", "margin_mm",
          "active", "target_id", "reason")


def plot_recording(path):
    os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "strawberry-controller-plot"))
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    rows = [row for row in rows if row["elapsed_time_s"] != ""]
    valid = [row for row in rows if row["distance_mm"] != ""]
    if len(valid) < 2:
        print("Not enough distance samples to plot. Select Assisted mode and hold Z while recording.")
        return False
    times = [float(row["elapsed_time_s"]) for row in rows]
    distance = [float(row["distance_mm"]) if row["distance_mm"] else math.nan for row in rows]
    margin = [float(row["margin_mm"]) if row["margin_mm"] else math.nan for row in rows]
    fig, ax = plt.subplots(figsize=(6.4, 3.8), constrained_layout=True)
    ax.plot(times, distance, color="#1764a0", linewidth=1.8, label="Measured axial distance")
    ax.plot(times, margin, color="#b63b35", linestyle="--", linewidth=1.4,
            label="Configured stopping margin")
    ax.set(xlabel="Elapsed simulation time (s)", ylabel="Tip-to-flower-plane distance (mm)")
    ax.set_ylim(bottom=min(0., min(float(row["distance_mm"]) for row in valid) - 1.))
    ax.grid(alpha=.25)
    ax.legend(frameon=False)
    for suffix in (".png", ".pdf"):
        output = path.with_suffix(suffix)
        fig.savefig(output, dpi=300)
        print(f"Saved {output}")
    plt.close(fig)
    minimum = min(float(row["distance_mm"]) for row in valid)
    print(f"Samples: {len(valid)}; minimum estimated-plane distance: {minimum:.3f} mm")
    return True


def record(path):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = Node("assisted_approach_recorder", parameter_overrides=[Parameter("use_sim_time", value=True)])
    first_time = previous_time = target = margin = None
    count = 0
    stop_reason = None
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        with path.open("x", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()

            def receive(message):
                nonlocal first_time, previous_time, target, margin, count, stop_reason
                try:
                    state = json.loads(message.data)
                    if not isinstance(state, dict):
                        return
                except (ValueError, TypeError):
                    return
                now = node.get_clock().now().nanoseconds / 1e9
                if now <= 0.:
                    return
                if previous_time is not None and now < previous_time:
                    stop_reason = "Simulation clock reset; stopped to keep one time axis."
                    return
                previous_time = now
                active = state.get("active") is True
                distance = state.get("distance") if active else None
                if isinstance(distance, bool) or not isinstance(distance, (int, float)) or not math.isfinite(distance):
                    distance = None
                if distance is not None:
                    if target is not None and state.get("targetId") != target:
                        stop_reason = "Selected target changed; stopped to keep one flower per plot."
                        return
                    value = state.get("approachClearance")
                    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
                        margin = value * 1000.
                    if first_time is None:
                        first_time, target = now, state.get("targetId")
                        print(f"Recording flower {target}. Perform the inward approach, then release Z and press Ctrl+C here.", flush=True)
                    count += 1
                writer.writerow(dict(simulation_time_s=now,
                    elapsed_time_s="" if first_time is None else now-first_time,
                    distance_mm="" if distance is None else distance*1000.,
                    margin_mm="" if margin is None else margin,
                    active=active, target_id=state.get("targetId", ""), reason=state.get("reason", "")))
                stream.flush()

            node.create_subscription(String, "/strawberry/assisted_state", receive, 100)
            print(f"Saving {path}\nWaiting for Assisted distance data. This recorder does not move the robot.", flush=True)
            try:
                while rclpy.ok() and stop_reason is None:
                    rclpy.spin_once(node, timeout_sec=.2)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if stop_reason:
        print(stop_reason)
    if count == 0:
        print("No active distance data received. Check Assisted mode, target selection, and ROS_DOMAIN_ID.")
    return plot_recording(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="New CSV path; existing CSV files are not overwritten")
    parser.add_argument("--plot-csv", type=Path, help="Replot an existing recording without ROS or simulation")
    args = parser.parse_args()
    if args.output and args.plot_csv:
        parser.error("Choose recording with --output or replotting with --plot-csv")
    if args.plot_csv:
        return 0 if plot_recording(args.plot_csv) else 1
    path = args.output or Path("run") / f"assisted-approach-{datetime.now():%Y%m%d-%H%M%S}.csv"
    if path.suffix != ".csv":
        parser.error("--output must end in .csv")
    if path.exists():
        parser.error(f"Recording already exists: {path}")
    return 0 if record(path) else 1


if __name__ == "__main__":
    raise SystemExit(main())
