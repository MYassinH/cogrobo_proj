#!/usr/bin/env python3
"""Plot a recorded assisted demonstration as one three-panel report figure."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import tempfile

os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "strawberry-controller-plot"))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator


PHASES = {
    "alignment_hold": ("Alignment / hold", "#ded9ee"),
    "cursor": ("Cursor movement", "#d3e8f6"),
    "approach": ("Z approach", "#d9ebd5"),
    "idle_or_stopped": ("Stopped", "#f4bd7a"),
}


def values(rows, key):
    return [float(row[key]) if row.get(key) else math.nan for row in rows]


def finite_pairs(times, series):
    return [(t, value) for t, value in zip(times, series) if math.isfinite(value)]


def make_plot(directory, show_margin=True):
    with (directory / "measurements.csv").open(newline="") as stream:
        all_rows = list(csv.DictReader(stream))
    first = next((i for i, row in enumerate(all_rows)
                  if row["active"] == "True" and row["input_phase"] != "idle_or_stopped"
                  and row["distance_mm"]), None)
    if first is None:
        raise ValueError("No active assisted measurements found")
    target = all_rows[first]["target_id"]
    segment = all_rows[first]["clock_segment"]
    rows = []
    for row in all_rows[first:]:
        if row["clock_segment"] != segment or row["target_id"] not in ("", target):
            break
        rows.append(row)
    start = float(rows[0]["simulation_time_s"])
    times = [float(row["simulation_time_s"])-start for row in rows]
    if len(rows) < 2 or times[-1] <= 0.:
        raise ValueError("Not enough samples for a time plot")

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10,
                         "axes.labelsize": 10.5, "legend.fontsize": 9,
                         "pdf.fonttype": 42, "ps.fonttype": 42})
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(7.2, 6.5))
    fig.subplots_adjust(left=.14, right=.97, bottom=.095, top=.91, hspace=.23)

    intervals = []
    begin = 0
    for i in range(1, len(rows)+1):
        if i == len(rows) or rows[i]["input_phase"] != rows[begin]["input_phase"]:
            finish = times[i] if i < len(rows) else times[-1]
            phase = rows[begin]["input_phase"]
            intervals.append(dict(phase=phase, start_s=times[begin], end_s=finish))
            color = PHASES.get(phase, (phase, "#eeeeee"))[1]
            for ax in axes:
                ax.axvspan(times[begin], finish, color=color, alpha=.6, linewidth=0, zorder=0)
            begin = i

    traces = [
        ("alignment_error_deg", "(a) Pointing error (deg)", "#6b4690", "deg"),
        ("lateral_error_mm", "(b) Lateral offset (mm)", "#1764a0", "mm"),
        ("distance_mm", "(c) Axial distance (mm)", "#27753c", "mm"),
    ]
    metrics = {}
    for ax, (key, label, color, unit) in zip(axes, traces):
        series = values(rows, key)
        pairs = finite_pairs(times, series)
        if not pairs:
            raise ValueError(f"No measurements for {key}")
        ax.plot(times, series, color=color, linewidth=1.7, zorder=3)
        first_t, first_v = pairs[0]
        last_t, last_v = pairs[-1]
        metrics[key] = dict(initial=first_v, final=last_v, minimum=min(v for _, v in pairs),
                            final_measurement_time_s=last_t)
        ax.plot(last_t, last_v, "o", color=color, markersize=3, zorder=4)
        final_label = f"{last_v:.2f} deg" if unit == "deg" else f"{last_v:.1f} mm"
        ax.annotate(final_label, (last_t, last_v), xytext=(-8, 12),
                    textcoords="offset points", ha="right", color=color,
                    fontsize=9, bbox=dict(facecolor="white", edgecolor="none", alpha=.85, pad=2))
        ax.set_ylabel(label)
        ax.set_xlim(0., times[-1])
        ax.set_ylim(bottom=min(0., min(v for _, v in pairs)*1.05))
        ax.yaxis.set_major_locator(MaxNLocator(5))
        ax.grid(axis="y", color="white", linewidth=.8)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    for ax, key, label in (
        (axes[1], "line_tolerance_mm", "Guidance tolerance"),
        (axes[2], "margin_mm", "Configured margin"),
    ):
        if key == "margin_mm" and not show_margin:
            continue
        entries = [v for v in values(rows, key) if math.isfinite(v)]
        if not entries:
            continue
        if max(entries)-min(entries) > 1e-6:
            raise ValueError(f"{key} changed during the run; plot separate configurations")
        level = entries[0]
        ax.axhline(level, color="#555555", linewidth=1., linestyle=(0, (4, 3)), zorder=2)
        ax.text(1., level, f"  {label}: {level:g} mm", va="bottom", fontsize=8.5,
                color="#444444", bbox=dict(facecolor="white", edgecolor="none", alpha=.8, pad=1))
    axes[-1].set_xlabel("Elapsed simulation time (s)")
    handles = [Patch(facecolor=color, edgecolor="none", alpha=.8, label=label)
               for label, color in PHASES.values()]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(.54, .99),
               ncol=4, frameon=False, columnspacing=1.2, handlelength=1.2)
    output = directory / "controller_performance"
    for ext in (".png", ".pdf"):
        fig.savefig(output.with_suffix(ext), dpi=300)
        print(output.with_suffix(ext).resolve())
    plt.close(fig)
    summary = dict(source_csv=str((directory / "measurements.csv").resolve()),
                   target_id=target, clock_segment=segment, start_simulation_time_s=start,
                   duration_simulation_s=times[-1], plotted_rows=len(rows),
                   configured_margin_shown=show_margin,
                   metrics=metrics, input_intervals=intervals,
                   notes=["Unsmoothed recorded samples; missing values are left as gaps.",
                          "Phase shading denotes input, not successful completion of a task.",
                          "Alignment / hold includes B-only holding after other actions.",
                          "Distances are relative to the locked estimated flower geometry."])
    output.with_suffix(".json").write_text(json.dumps(summary, indent=2)+"\n")
    print(json.dumps(metrics, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directory", type=Path)
    parser.add_argument("--hide-margin", action="store_true",
                        help="Omit the configured axial stopping-margin line and label")
    args = parser.parse_args()
    make_plot(args.run_directory, show_margin=not args.hide_margin)
