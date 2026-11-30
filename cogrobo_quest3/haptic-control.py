#!/usr/bin/env python3
"""Start/stop the optional Touch X adapter without editing simulation or Quest controls."""
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parent
PID=ROOT/'logs/touchx-assisted-bridge.pid'
EXPECTED=ROOT/'haptic/bridge.py'
WINDOWS=Path('/mnt/c/Users/hp/AppData/Local/CogroboTouchX/TouchXAssisted.exe')
sys.path.insert(0,str(ROOT/'haptic'))
from cpu_budget import reserve, restore


def owned():
    try:
        pid=int(PID.read_text());proc=Path('/proc')/str(pid)
        if proc.stat().st_uid!=os.getuid():return None
        args=[os.fsdecode(x) for x in (proc/'cmdline').read_bytes().split(b'\0') if x]
        cwd=(proc/'cwd').resolve()
        if any((cwd/arg).resolve()==EXPECTED for arg in args[:3]):return pid
    except (OSError,ValueError):pass
    return None


def winpath(path):
    return subprocess.check_output(['wslpath','-w',str(path)],text=True).strip()


def windows(action):
    command=['powershell.exe','-NoProfile','-ExecutionPolicy','Bypass','-File',winpath(ROOT/'haptic/Windows-Session.ps1'),'-Action',action]
    if action=='start':command+=['-Config',winpath(ROOT/'logs/touchx-assisted-connection.json')]
    subprocess.run(command,check=True)


def stop():
    try:windows('stop')
    finally:
        pid=owned()
        if pid:
            os.kill(pid,signal.SIGTERM);end=time.monotonic()+5
            while owned()==pid and time.monotonic()<end:time.sleep(.1)
            if owned()==pid:os.kill(pid,signal.SIGKILL)
        restore(ROOT)
        print('Touch X adapter stopped. Simulation and Quest session are unchanged.',flush=True)


def start():
    if not WINDOWS.exists():
        subprocess.run(['powershell.exe','-NoProfile','-ExecutionPolicy','Bypass','-File',winpath(ROOT/'haptic/Install-Windows.ps1')],check=True)
    # Reuse a running PC/Quest viewer; never reopen it or change its scene.
    subprocess.run([sys.executable,str(ROOT/'simulation-control.py'),'start'],check=True)
    if not owned():
        with (ROOT/'logs/touchx-assisted-bridge.log').open('ab') as output:
            child=subprocess.Popen(['bash',str(ROOT/'haptic/run-bridge.sh'),*sys.argv[2:]],cwd=ROOT,
                stdin=subprocess.DEVNULL,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
        PID.write_text(str(child.pid));end=time.monotonic()+10
        config=ROOT/'logs/touchx-assisted-connection.json'
        while time.monotonic()<end:
            if child.poll() is not None:raise RuntimeError('Touch X bridge failed; see logs/touchx-assisted-bridge.log')
            if owned() and config.exists() and config.stat().st_mtime>=time.time()-10:break
            time.sleep(.1)
        else:raise RuntimeError('Touch X bridge startup timed out')
    try:
        allocation=reserve(ROOT,owned())
        if allocation:print('Reserved two CPU threads for low-latency haptic feedback; restored on stop.',flush=True)
        windows('start')
    except Exception:
        stop();raise
    print('Choose Assisted mode (M), select a flower, and leave PC mouse/keyboard control OFF (C).\n'
          'Press the stylus button once to activate; press again to stop motion and forces.\n'
          'Wall force follows the SDK continuous rating (up to 1.75 N); centring cap: 0.8 N. Use Stop Touch X Assisted.cmd to release the device.',flush=True)


def main():
    (ROOT/'logs').mkdir(exist_ok=True)
    action=sys.argv[1] if len(sys.argv)>1 else 'status'
    with (ROOT/'logs/touchx-assisted-session.lock').open('w') as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise RuntimeError('A Touch X start/stop operation is still running')
        if action=='start':start()
        elif action=='stop':stop()
        elif action=='status':
            print('Touch X bridge: '+('running' if owned() else 'stopped'));windows('status')
        else:raise RuntimeError('Use start, stop, or status')


if __name__=='__main__':
    try:main()
    except (OSError,RuntimeError,subprocess.SubprocessError) as error:
        print('ERROR: '+str(error),file=sys.stderr);sys.exit(1)
