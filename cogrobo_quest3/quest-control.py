#!/usr/bin/env python3
"""Start a fresh simulation and USB Quest stream, or close the whole session."""
import fcntl
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent
ADB = Path('/mnt/c/Users/hp/AppData/Local/CogroboQuest/platform-tools/adb.exe')
SERIAL = '2G97C5ZJ26003T'
PACKAGE = 'org.cogrobo.quest3roboteye'
ACTIVITY = PACKAGE + '/com.unity3d.player.UnityPlayerGameActivity'
PAIRING = Path.home() / '.config/cogrobo-quest3/quest-connection.json'
LOG = ROOT / 'logs/bridge-launcher.log'


def adb(*args):
    result = subprocess.run([str(ADB), '-s', SERIAL, *args], capture_output=True,
                            text=True, timeout=25)
    if result.returncode:
        raise RuntimeError((result.stderr or result.stdout).strip())
    return result.stdout.strip()


def helper(name, action):
    subprocess.run([sys.executable, str(ROOT / name), action], check=True, cwd=ROOT)


def stop():
    errors = []
    # A disconnected headset must never prevent the computer simulation closing.
    try:
        connected = adb('get-state') == 'device'
    except (RuntimeError, subprocess.TimeoutExpired):
        connected = False
        print('Quest disconnected; closing the computer session.', flush=True)
    for args in ([('shell', 'am', 'force-stop', PACKAGE),
                  ('reverse', '--remove', 'tcp:15110')] if connected else []):
        try:
            adb(*args)
        except (RuntimeError, subprocess.TimeoutExpired) as error:
            if not (args[0] == 'reverse' and "listener 'tcp:15110' not found" in str(error)):
                print('Quest cleanup: ' + str(error), flush=True)
    for name in ('quest-session.py', 'simulation-control.py'):
        try:
            helper(name, 'stop')
        except subprocess.CalledProcessError as error:
            errors.append(str(error))
    if errors:
        raise RuntimeError('; '.join(errors))
    print('Simulation and Quest stream closed.', flush=True)


def wait_ready(offset, headset=False):
    deadline = time.monotonic() + (40 if headset else 150)
    while time.monotonic() < deadline:
        with LOG.open() as stream:
            stream.seek(offset)
            lines = stream.read().splitlines()
        health = [json.loads(line.split(': ', 1)[1]) for line in lines
                  if line.startswith('QUEST_HEALTH: ')]
        if health:
            last = health[-1]
            if (last['fresh'] and last['mode'] in ('manual','assisted','autonomous') and last['videoAge'] < .75
                    and (not headset or last['inputAge'] < .25)):
                return
        time.sleep(.5)
    raise RuntimeError('Timed out waiting for ' + ('Quest stream' if headset else 'initial robot pose')
                       + '. See logs/bridge-launcher.log and logs/pc-renderer.log.')


def start():
    try:
        connected = adb('get-state') == 'device'
    except (RuntimeError, subprocess.TimeoutExpired):
        connected = False
    if not connected:
        raise RuntimeError('Connect the Quest by USB and allow USB debugging inside the headset.')
    if PACKAGE not in adb('shell', 'pm', 'list', 'packages', PACKAGE):
        raise RuntimeError('The Quest robot-eye viewer is not installed.')
    print('Closing the previous session before starting a fresh world...', flush=True)
    stop()
    offset = LOG.stat().st_size if LOG.exists() else 0
    try:
        helper('quest-session.py', 'start')
        print('Waiting for initial robot pose and live video...', flush=True)
        wait_ready(offset)
        adb('reverse', 'tcp:15110', 'tcp:15110')
        target = '/sdcard/Android/data/' + PACKAGE + '/files'
        adb('shell', 'mkdir', '-p', target)
        source = subprocess.check_output(['wslpath', '-w', str(PAIRING)], text=True).strip()
        adb('push', source, target + '/quest-connection.json')
        print(adb('shell', 'am', 'start', '-n', ACTIVITY), flush=True)
        wait_ready(offset, headset=True)
        print('READY: fresh simulation and USB robot-eye stream are running.\n'
              'Wear the Quest. Release, then hold the RIGHT SIDE GRIP for head control.\n'
              'Run Stop Cogrobo Quest.cmd to close everything.', flush=True)
    except Exception:
        print('Startup failed; closing the partial session.', flush=True)
        stop()
        raise


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ('start', 'stop'):
        raise RuntimeError('Usage: quest-control.py start|stop')
    (ROOT / 'logs').mkdir(exist_ok=True)
    with (ROOT / 'logs/session-control.lock').open('w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('Another start/stop operation is still running. Wait for it to finish.')
        (start if sys.argv[1] == 'start' else stop)()


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, OSError, subprocess.SubprocessError) as error:
        print('ERROR: ' + str(error), file=sys.stderr, flush=True)
        sys.exit(1)
