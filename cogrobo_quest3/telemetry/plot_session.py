"""Own the optional read-only plot process alongside the PC simulation."""
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / 'logs'
PID = LOGS / 'assisted-position-plot.pid'
STATUS = LOGS / 'assisted-position-plot-status.json'
EXPECTED = ROOT / 'telemetry/assisted_positions.py'


def owned():
    try:
        pid = int(PID.read_text())
        proc = Path('/proc') / str(pid)
        if proc.stat().st_uid != os.getuid():
            return None
        args = [os.fsdecode(x) for x in (proc / 'cmdline').read_bytes().split(b'\0') if x]
        cwd = (proc / 'cwd').resolve()
        if any((cwd / arg).resolve() == EXPECTED for arg in args[:3]):
            return pid
    except (OSError, ValueError):
        pass
    return None


def start():
    LOGS.mkdir(exist_ok=True)
    with (LOGS / 'assisted-position-plot.lock').open('w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if owned():
            return
        with (LOGS / 'assisted-position-plot.log').open('ab') as log:
            child = subprocess.Popen(['bash', str(ROOT / 'telemetry/run-position-plot.sh')],
                                     cwd=ROOT, stdin=subprocess.DEVNULL, stdout=log,
                                     stderr=subprocess.STDOUT, start_new_session=True)
        PID.write_text(str(child.pid))
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if child.poll() is not None:
                raise RuntimeError('Position plot failed; see logs/assisted-position-plot.log')
            try:
                state = json.loads(STATUS.read_text())
                if state.get('pid') == child.pid and state.get('running'):
                    print('Assisted XYZ plots enabled; they open automatically in Assisted mode.')
                    return
            except (OSError, ValueError):
                pass
            time.sleep(.1)
        child.terminate()
        raise RuntimeError('Position plot startup timed out; see logs/assisted-position-plot.log')


def stop():
    LOGS.mkdir(exist_ok=True)
    with (LOGS / 'assisted-position-plot.lock').open('w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        pid = owned()
        if pid:
            try:
                os.kill(pid, signal.SIGTERM)
            except ProcessLookupError:
                return
            deadline = time.monotonic() + 10
            while owned() == pid and time.monotonic() < deadline:
                time.sleep(.1)
            if owned() == pid:
                os.kill(pid, signal.SIGKILL)
            print('Assisted XYZ plots stopped; recorded positions saved.')
        PID.unlink(missing_ok=True)
