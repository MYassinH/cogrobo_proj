#!/usr/bin/env python3
"""Plot measured contact-tip XYZ versus simulation time; never publish commands."""
import argparse
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import time
from zoneinfo import ZoneInfo

ROOT = Path(__file__).resolve().parents[1]
FRAME = 'gazebo_world'
COLUMNS = ('time_s', 'sim_time_s', 'x_m', 'y_m', 'z_m', 'target_id', 'phase', 'control_phase')
PHASES = {'waiting': ('Waiting / planning', '#b9c0c9'),
          'automatic': ('Automatic approach', '#8ab6f0'),
          'haptic': ('Haptic control', '#f3bd66'),
          'assisted': ('PC Assisted input', '#cdd3db')}
EXECUTION_PHASES = ('positioning', 'aligning', 'approaching')


def approach_target(state):
    """Use the commanded endpoint in the measured tip's world frame."""
    target = state.get('target') or {}
    workspace = state.get('workspace') or {}
    if not isinstance(target, dict) or not isinstance(workspace, dict):
        return None, None
    if workspace.get('shape') == 'hemisphere':
        if (workspace.get('targetId') is not None and target.get('id') is not None and
                workspace['targetId'] != target['id']):
            return None, None
        value, source = workspace.get('entry'), 'workspace.entry'
    else:
        value, source = target.get('standoff'), 'target.standoff'
    if (not isinstance(value, (list, tuple)) or len(value) != 3 or
            any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        return None, None
    return tuple(float(v) for v in value), source


class Recording:
    def __init__(self, directory, state):
        now = datetime.now(ZoneInfo('Asia/Dubai'))
        self.base = directory / ('assisted-xyz-' + now.strftime('%Y%m%d-%H%M%S-%f'))
        self.csv_path = self.base.with_suffix('.csv')
        self.png_path = self.base.with_suffix('.png')
        self.metadata_path = self.base.with_suffix('.json')
        self.file = self.csv_path.open('x', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(COLUMNS)
        self.file.flush()
        self.started_at = now.isoformat()
        self.source_session = state.get('session')
        self.tip_frame = state.get('tipFrame', 'flower_contact_tip')
        self.origin = float(state['poseStamp'])
        self.last_stamp = None
        self.last_state_stamp = None
        self.last_flush = time.monotonic()
        self.rows = []
        self.segments = []
        self.automatic_start_s = None
        self.automatic_end_s = None
        self.automatic_target_m = None
        self.automatic_target_source = None

    def append(self, state, control_phase='assisted'):
        stamp = float(state['poseStamp'])
        row = (stamp - self.origin, stamp, *map(float, state['tipPosition']),
               (state.get('target') or {}).get('id', ''), state.get('phase', ''), control_phase)
        if self.automatic_target_m is None or self.automatic_end_s is None:
            goal, source = approach_target(state)
            if goal is not None and (self.automatic_target_source != 'workspace.entry' or source == 'workspace.entry'):
                self.automatic_target_m, self.automatic_target_source = goal, source
        if control_phase == 'automatic' and self.automatic_start_s is None:
            self.automatic_start_s = row[0]
        if (self.automatic_start_s is not None and self.automatic_end_s is None and
                (state.get('hapticPrepared') is True or state.get('phase') in ('prepared', 'reached'))):
            self.automatic_end_s = row[0]
        if self.segments and self.segments[-1]['phase'] == control_phase:
            self.segments[-1]['end_s'] = row[0]
        else:
            if self.segments:
                self.segments[-1]['end_s'] = row[0]
            self.segments.append(dict(phase=control_phase, start_s=row[0], end_s=row[0]))
        self.writer.writerow(row)
        self.rows.append(row)
        self.last_stamp = stamp
        self.last_state_stamp = float(state['stamp'])
        if time.monotonic() - self.last_flush >= 1:
            self.file.flush()
            self.last_flush = time.monotonic()

    def finish(self, reason):
        self.file.flush()
        self.file.close()
        metadata = dict(started_at=self.started_at, coordinate_frame=FRAME,
                        tip_frame=self.tip_frame, source_session=self.source_session,
                        time_axis='seconds of simulation time since first recorded pose in this run',
                        measured=True, columns=list(COLUMNS), samples=len(self.rows),
                        phase_segments=self.segments,
                        automatic_start_s=self.automatic_start_s,
                        automatic_end_s=self.automatic_end_s,
                        automatic_target_m=self.automatic_target_m,
                        automatic_target_source=self.automatic_target_source,
                        phase_labels={key: value[0] for key, value in PHASES.items()},
                        duration_sim_s=self.rows[-1][0] if self.rows else 0.,
                        end_reason=reason, csv=str(self.csv_path), png=str(self.png_path))
        self.metadata_path.write_text(json.dumps(metadata, indent=2) + '\n')


class Recorder:
    """Record each latched haptic activation; preserve PC-only Assisted plotting."""
    def __init__(self, directory, on_start=None, on_finish=None, clock=time.monotonic,
                 discovery_grace=0.):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.on_start, self.on_finish, self.clock = on_start, on_finish, clock
        self.mode, self.mode_seen = None, -math.inf
        self.assisted_since = -math.inf
        self.discovery_grace = discovery_grace
        self.haptic_known, self.engaged = False, False
        self.haptic_seen, self.haptic = -math.inf, {}
        self.last_end_reason = None
        self.current = self.last = None
        self.last_sample_received = -math.inf
        self.completed = []

    def mode_state(self, state):
        mode = state.get('mode')
        if mode not in ('manual', 'assisted', 'autonomous'):
            return
        if mode == 'assisted' and self.mode != 'assisted':
            self.assisted_since = self.clock()
            if self.clock() - self.haptic_seen > 1.:
                self.haptic_known, self.engaged = False, False
        if mode != 'assisted':
            self.finish('left_assisted_mode')
        self.mode, self.mode_seen = mode, self.clock()

    def haptic_state(self, state):
        # 'active' can drop while planning/centring or waiting for the input gate.
        # Only the native latched toggle 'engaged' defines the button-on/off run.
        engaged = state.get('engaged')
        if type(engaged) is not bool:
            return
        if not engaged:
            self.finish('haptic_deactivated' if self.engaged else 'waiting_for_haptic_activation')
        elif not self.engaged:
            self.finish('haptic_activated')
        self.haptic_known, self.engaged = True, engaged
        self.haptic_seen, self.haptic = self.clock(), dict(state)

    def motion_state(self, state):
        if self.mode != 'assisted' or self.clock() - self.mode_seen > 1.:
            return False
        if self.haptic_known:
            if self.clock() - self.haptic_seen > 1.:
                self.finish('haptic_status_stale')
                return False
            if not self.engaged:
                return False
        elif self.clock() - self.assisted_since < self.discovery_grace:
            return False
        try:
            position = state['tipPosition']
            if not isinstance(position, (list, tuple)) or len(position) != 3:
                return False
            stamp, published = float(state['poseStamp']), float(state['stamp'])
            if not all(math.isfinite(float(v)) for v in (*position, stamp, published)):
                return False
            if stamp <= 0 or not -.1 <= published - stamp <= .5:
                return False
        except (ValueError, TypeError, KeyError):
            return False
        current = self.current
        if current:
            restarted = (state.get('session') and current.source_session and
                         state['session'] != current.source_session)
            clock_reset = (stamp < current.last_stamp - .5 and
                           published < current.last_state_stamp - .5)
            if restarted or clock_reset:
                self.finish('simulator_reset')
            elif stamp <= current.last_stamp:
                return False
        if self.current is None:
            self.current = self.last = Recording(self.directory, state)
            self.last_end_reason = None
            if self.on_start:
                self.on_start(self.current)
        if self.haptic_known:
            guidance = self.haptic.get('guidance_phase')
            if guidance == 'free':
                phase = 'haptic'
            elif guidance == 'centering':
                phase = 'waiting'
            else:
                phase = 'automatic' if state.get('phase') in EXECUTION_PHASES else 'waiting'
        elif state.get('trajectoryActive'):
            phase = 'automatic' if state.get('phase') in EXECUTION_PHASES else 'waiting'
        else:
            phase = 'assisted'
        self.current.append(state, phase)
        self.last_sample_received = self.clock()
        return True

    def finish(self, reason='plot_stopped'):
        if self.current:
            recording, self.current = self.current, None
            self.last_end_reason = reason
            recording.finish(reason)
            if self.on_finish:
                self.on_finish(recording)
            self.completed.append(str(recording.csv_path))


class PositionFigure:
    def __init__(self):
        from matplotlib.figure import Figure
        self.figure = Figure(figsize=(9.4, 6.8), dpi=100)
        self.axes = self.figure.subplots(3, 1, sharex=True)
        self.lines = []
        self.spans = []
        self.target_lines = []
        self.target_labels = []
        self.last_key = None
        for axis, name, color in zip(self.axes, 'XYZ', ('#246bb3', '#16856b', '#bd5b18')):
            self.lines.append(axis.plot([], [], color=color, linewidth=1.6)[0])
            axis.set_ylabel(f'{name} position (m)')
            axis.ticklabel_format(axis='y', style='plain', useOffset=False)
            axis.grid(True, color='#dce1e6', linewidth=.7)
        self.axes[-1].set_xlabel('Time in run (simulation seconds)')
        self.figure.suptitle('Measured end-effector position — Assisted mode')
        self.legend = self.make_legend(False)
        self.has_pc_legend = False
        self.figure.text(.5, .015, f'Contact tip • {FRAME} coordinates • full data saved as CSV',
                         ha='center', fontsize=9, color='#485566')
        self.figure.subplots_adjust(left=.12, right=.97, bottom=.105, top=.88, hspace=.22)

    def make_legend(self, has_pc):
        from matplotlib.patches import Patch
        from matplotlib.lines import Line2D
        phases = ('waiting', 'automatic', 'haptic', 'assisted') if has_pc else ('waiting', 'automatic', 'haptic')
        handles = [Patch(facecolor=PHASES[p][1], alpha=.35, label=PHASES[p][0]) for p in phases]
        handles.append(Line2D([], [], color='#384152', linestyle='--', linewidth=1.3,
                              label='Automatic approach target'))
        return self.figure.legend(handles=handles, loc='upper center', bbox_to_anchor=(.55, .95),
                                  ncol=len(handles), frameon=False, fontsize=8)

    def update(self, recording):
        if not recording or not recording.rows:
            return False
        key = (id(recording), len(recording.rows))
        if key == self.last_key:
            return False
        self.last_key = key
        for span in self.spans:
            span.remove()
        self.spans.clear()
        for line in self.target_lines:
            line.remove()
        self.target_lines.clear()
        for label in self.target_labels:
            label.remove()
        self.target_labels.clear()
        has_pc = any(segment['phase'] == 'assisted' for segment in recording.segments)
        if has_pc != self.has_pc_legend:
            self.legend.remove()
            self.legend = self.make_legend(has_pc)
            self.has_pc_legend = has_pc
        # Keep GUI work bounded; CSV retains every measured sample.
        rows = recording.rows
        stride = max(1, math.ceil(len(rows) / 2000))
        shown = rows[::stride]
        if shown[-1] is not rows[-1]:
            shown = [*shown, rows[-1]]
        times = [row[0] for row in shown]
        for i, (axis, line) in enumerate(zip(self.axes, self.lines)):
            values = [row[2 + i] for row in shown]
            line.set_data(times, values)
            target = recording.automatic_target_m[i] if recording.automatic_target_m is not None else None
            if target is not None:
                self.target_lines.append(axis.axhline(target, color='#384152', linestyle='--',
                                                       linewidth=1.3, zorder=3))
                self.target_labels.append(axis.annotate(
                    f'Target {"XYZ"[i]}: {target:.4f} m', (1., target),
                    xycoords=axis.get_yaxis_transform(), xytext=(-4, 4),
                    textcoords='offset points', fontsize=8, color='#384152',
                    va='bottom', ha='right'))
            axis.relim()
            axis.set_autoscaley_on(True)
            axis.autoscale_view()
            axis.margins(x=.02, y=.1)
            # Do not magnify micrometre-scale settling into apparent large motion.
            extent = values if target is None else [*values, target]
            lower, upper = min(extent), max(extent)
            if upper - lower < .01:
                middle = (lower + upper) / 2
                axis.set_ylim(middle - .005, middle + .005)
            for segment in recording.segments:
                self.spans.append(axis.axvspan(segment['start_s'], segment['end_s'],
                                               color=PHASES[segment['phase']][1],
                                               alpha=.25, linewidth=0, zorder=0))
        return True

    def save(self, recording):
        self.update(recording)
        self.figure.savefig(recording.png_path, dpi=150)


def constrain_cpu():
    """Keep plotting work off the two cores reserved for haptic feedback."""
    try:
        available = sorted(os.sched_getaffinity(0))
        if len(available) >= 6:
            os.sched_setaffinity(0, available[2:])
        os.nice(5)
    except (OSError, AttributeError):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'recordings/assisted-positions')
    parser.add_argument('--status-file', type=Path, default=ROOT / 'logs/assisted-position-plot-status.json')
    parser.add_argument('--headless', action='store_true', help='Record and export without a live window')
    args = parser.parse_args()
    constrain_cpu()
    # Import ROS and GUI only at runtime; the recorder is testable without ROS.
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    import matplotlib
    matplotlib.use('Agg' if args.headless else 'TkAgg')
    figure = PositionFigure()
    window = canvas = label = None
    if not args.headless:
        import tkinter as tk
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        window = tk.Tk()
        window.title('Assisted end-effector position — X / Y / Z')
        window.geometry('960x760')
        window.withdraw()
        label = tk.StringVar(value='Waiting for Assisted mode')
        tk.Label(window, textvariable=label, anchor='w', padx=16, pady=8).pack(fill='x')
        canvas = FigureCanvasTkAgg(figure.figure, master=window)
        canvas.get_tk_widget().pack(fill='both', expand=True)
        # Hiding the window does not interrupt recording or later automatic opening.
        window.protocol('WM_DELETE_WINDOW', window.withdraw)

    def opened(recording):
        if window:
            window.deiconify()
            window.lift()

    def finished(recording):
        figure.save(recording)
        if canvas:
            canvas.draw_idle()

    recorder = Recorder(args.output, on_start=opened, on_finish=finished, discovery_grace=.5)
    rclpy.init()
    node = rclpy.create_node('assisted_position_plot')
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def receive(message, callback):
        try:
            state = json.loads(message.data)
            if isinstance(state, dict):
                callback(state)
        except (ValueError, TypeError):
            pass

    # Deliberately subscriptions only: this process cannot command robot or haptics.
    def mode_received(state):
        previous = recorder.mode
        recorder.mode_state(state)
        if window and recorder.mode == 'assisted' and previous != 'assisted':
            window.deiconify()
            window.lift()

    node.create_subscription(String, '/strawberry/control_mode',
                             lambda m: receive(m, mode_received), 10)
    node.create_subscription(String, '/strawberry/flower_motion_state',
                             lambda m: receive(m, recorder.motion_state), 10)
    node.create_subscription(String, '/strawberry/touchx_status',
                             lambda m: receive(m, recorder.haptic_state), 10)
    stopped = False
    last_draw = last_status = -math.inf

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    def write_status(running=True):
        recording = recorder.current or recorder.last
        data = dict(pid=os.getpid(), running=running, mode=recorder.mode,
                    recording=recorder.current is not None, coordinate_frame=FRAME,
                    position_units='m', time_units='simulation seconds', axes=['X', 'Y', 'Z'],
                    samples=len(recording.rows) if recording else 0,
                    haptic_managed=recorder.haptic_known, haptic_engaged=recorder.engaged,
                    end_reason=recorder.last_end_reason,
                    phase_segments=recording.segments if recording else [],
                    automatic_end_s=recording.automatic_end_s if recording else None,
                    automatic_target_m=recording.automatic_target_m if recording else None,
                    automatic_target_source=recording.automatic_target_source if recording else None,
                    csv=str(recording.csv_path) if recording else None,
                    sample_age_wall_s=(time.monotonic() - recorder.last_sample_received
                                       if recorder.last_sample_received != -math.inf else None),
                    completed=recorder.completed, output=str(args.output),
                    window_visible=bool(window and window.state() != 'withdrawn'),
                    read_only=True)
        args.status_file.parent.mkdir(parents=True, exist_ok=True)
        temporary = args.status_file.with_suffix('.tmp')
        temporary.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')
        temporary.replace(args.status_file)

    def tick():
        nonlocal last_draw, last_status
        if stopped or not rclpy.ok():
            if window:
                window.quit()
            return
        start = time.monotonic()
        for _ in range(20):
            executor.spin_once(timeout_sec=0.)
            if time.monotonic() - start > .004:
                break
        now = time.monotonic()
        if now - last_draw >= .2:
            recording = recorder.current or recorder.last
            changed = figure.update(recording)
            if canvas:
                if changed:
                    canvas.draw_idle()
                if recorder.current:
                    state = 'LIVE' if now - recorder.last_sample_received < 1. else 'Waiting for fresh pose'
                    label.set(f'{state}  |  {len(recording.rows)} samples  |  {recording.csv_path.name}')
                elif recorder.haptic_known:
                    if recorder.last:
                        label.set(f'STOPPED — plot saved  |  Press Touch X once for a new run  |  {recorder.last.csv_path.name}')
                    else:
                        label.set('Ready — press the Touch X button once to start a new plot')
                else:
                    label.set(f'Waiting for Assisted mode  |  Saved in {args.output}')
            last_draw = now
        if now - last_status >= 1.:
            write_status()
            last_status = now
        if window:
            window.after(20, tick)

    print('Assisted XYZ plot ready; haptic toggle starts/stops runs; automatic/haptic phases shaded.', flush=True)
    write_status()
    try:
        if window:
            window.after(0, tick)
            window.mainloop()
        else:
            while not stopped and rclpy.ok():
                tick()
                time.sleep(.02)
    finally:
        recorder.finish()
        write_status(running=False)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if window:
            window.destroy()


if __name__ == '__main__':
    main()
