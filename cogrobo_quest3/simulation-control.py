"""Windows shortcuts call this helper inside Ubuntu-22.04."""
from pathlib import Path
import os
import signal
import subprocess
import sys
import time
import ctypes
import re
from telemetry.plot_session import start as start_position_plots, stop as stop_position_plots, owned as position_plot_pid

workspace = Path.home() / 'cogrobo_proj/strawberry_sim_ws'
run = workspace / 'run'
run.mkdir(exist_ok=True)


def show_viewer():
    """Restore and raise the existing WSLg viewer when a shortcut is used."""
    library = ctypes.CDLL('libX11.so.6')
    library.XOpenDisplay.argtypes = [ctypes.c_char_p]
    library.XOpenDisplay.restype = ctypes.c_void_p
    for name in ('XMapRaised', 'XRaiseWindow'):
        getattr(library, name).argtypes = [ctypes.c_void_p, ctypes.c_ulong]
    library.XFlush.argtypes = library.XCloseDisplay.argtypes = [ctypes.c_void_p]
    display = library.XOpenDisplay(None)
    if not display:
        print('Viewer started; the desktop display is unavailable to raise its window.')
        return
    try:
        for _ in range(30):
            tree = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True)
            match = re.search(r'(0x[0-9a-fA-F]+).*\("StrawberryPreview\.x86_64"', tree.stdout)
            if match:
                window = int(match.group(1), 16)
                library.XMapRaised(display, window)
                library.XRaiseWindow(display, window)
                library.XFlush(display)
                print('Laptop simulation window opened/restored.')
                return
            time.sleep(.2)
        print('Unity is starting; its window will appear when ready.')
    finally:
        library.XCloseDisplay(display)


def processes():
    for directory in Path('/proc').iterdir():
        if not directory.name.isdigit():
            continue
        try:
            if directory.stat().st_uid != os.getuid():
                continue
            args = directory.joinpath('cmdline').read_bytes().split(b'\0')
            env = directory.joinpath('environ').read_bytes().split(b'\0')
            pid = int(directory.name)
            backend = (any(Path(os.fsdecode(arg)).name == 'ros2' for arg in args[:2])
                       and b'strawberry_tiago.launch.py' in args
                       and os.fsencode('ROS_LOG_DIR=' + str(run / 'ros_logs')) in env)
            viewer = args[0] == os.fsencode(run / 'unity-player/StrawberryPreview.x86_64')
            if backend or viewer:
                yield pid, 'Gazebo backend' if backend else 'Unity viewer'
        except (OSError, ValueError, IndexError):
            continue


action = sys.argv[1] if len(sys.argv) > 1 else 'status'
owned = list(processes())
if action == 'start':
    if '--reopen-viewer' in sys.argv[2:]:
        # WSLg can keep a mapped X11 window after its Windows surface is gone.
        # A fresh viewer reliably recreates that surface; Gazebo stays running.
        for viewer_pid, kind in owned:
            if kind != 'Unity viewer':
                continue
            try:
                os.kill(viewer_pid, signal.SIGTERM)
            except ProcessLookupError:
                continue
            deadline = time.monotonic() + 8
            while any(pid == viewer_pid for pid, _ in processes()) and time.monotonic() < deadline:
                time.sleep(.1)
            if any(pid == viewer_pid for pid, _ in processes()):
                raise SystemExit('The old laptop viewer is still closing; Gazebo was left running.')
    if not any(kind == 'Gazebo backend' for _, kind in owned):
        with (run / 'gazebo-background.log').open('ab') as log:
            child = subprocess.Popen([str(workspace / 'sim.sh'), 'gazebo', '--headless'],
                                     cwd=workspace, stdin=subprocess.DEVNULL,
                                     stdout=log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        time.sleep(3)
        if child.poll() is not None:
            raise SystemExit('Gazebo did not start. See ' + str(run / 'gazebo-background.log'))
    subprocess.run([str(workspace / 'sim.sh'), 'unity'], cwd=workspace, check=True)
    show_viewer()
    start_position_plots()
elif action == 'stop':
    stop_position_plots()
    for pid, kind in sorted(owned, key=lambda item: item[1] != 'Unity viewer'):
        try:
            if kind == 'Gazebo backend':
                if os.getpgid(pid) != pid:
                    raise SystemExit('Refusing to stop a shared process group.')
                os.killpg(pid, signal.SIGINT)
            else:
                os.kill(pid, signal.SIGTERM)
            print('Stopping ' + kind)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + 25
    while list(processes()) and time.monotonic() < deadline:
        time.sleep(.5)
    remaining = list(processes())
    if remaining:
        # Some Gazebo/Unity shutdown paths stall after ROS has stopped. Only
        # terminate the already verified session processes and owned launch group.
        for pid,kind in remaining:
            try:
                if kind=='Gazebo backend':
                    if os.getpgid(pid)!=pid: raise SystemExit('Refusing to stop a shared process group.')
                    os.killpg(pid,signal.SIGKILL)
                else: os.kill(pid,signal.SIGKILL)
            except ProcessLookupError: pass
        deadline=time.monotonic()+5
        while list(processes()) and time.monotonic()<deadline: time.sleep(.1)
        if list(processes()): raise SystemExit('Shutdown is still pending; inspect the simulation logs.')
    print('Simulation stopped.')
elif action == 'status':
    for pid, kind in owned:
        print(f'{kind}: running (PID {pid})')
    if not owned:
        print('Simulation stopped.')
    print('Assisted XYZ plots: ' + ('running' if position_plot_pid() else 'stopped'))
else:
    raise SystemExit('Use start, stop, or status.')
