#!/usr/bin/env python3
"""Manage the Quest bridge and robot-eye capture in the desktop simulation."""
from pathlib import Path
import os
import signal
import subprocess
import sys
import time

root=Path(__file__).resolve().parent
logs=root/'logs'; logs.mkdir(exist_ok=True)
definitions={
    'bridge':(logs/'headset-session.pid',root/'host/quest_bridge.py'),
    'renderer':(logs/'pc-renderer.pid',root/'Unity/Builds/PCStream/PCStream.x86_64')}

def owned(name):
    file,expected=definitions[name]
    try:
        pid=int(file.read_text()); proc=Path('/proc')/str(pid)
        if proc.stat().st_uid!=os.getuid(): return None
        cwd=proc.joinpath('cwd').resolve()
        args=proc.joinpath('cmdline').read_bytes().split(b'\0')
        if any((cwd/os.fsdecode(arg)).resolve()==expected for arg in args if arg): return pid
    except (OSError,ValueError): pass
    return None

def desktop_environment():
    env=dict(os.environ,COGROBO_QUEST_STREAM='1')
    # A kernel graphics wait can also leave Gazebo's port held by defunct
    # threads. A new session cannot recover those resources itself.
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit(): continue
        try:
            if proc.stat().st_uid!=os.getuid(): continue
            if 'dxgglobal_acquire_process_adapter_lock' in (proc/'wchan').read_text():
                raise SystemExit('Windows GPU driver is locked. Restart Ubuntu/WSL before starting the simulation; the previous graphics processes cannot release their resources.')
        except OSError: pass
    return env

action=sys.argv[1] if len(sys.argv)>1 else 'status'
if action=='start':
    # Every Quest start also opens/restores the original laptop viewer.
    env=desktop_environment()
    subprocess.run([sys.executable,str(root/'simulation-control.py'),'start','--reopen-viewer'],check=True,env=env)
    # Robot-eye capture runs inside the PC viewer, using its complete live scene.
    for name in ('bridge',):
        if owned(name): print(name+': already running'); continue
        command=['bash',str(root/'run-bridge.sh'),'--allow-head-control'] if name=='bridge' else [str(definitions[name][1]),'-batchmode','-logFile',str(logs/'pc-renderer.log')]
        with (logs/(name+'-launcher.log')).open('ab') as log:
            child=subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        time.sleep(2)
        if child.poll() is not None: raise SystemExit(name+' failed; inspect '+str(logs))
        definitions[name][0].write_text(str(child.pid)); print(name+': started')
elif action=='stop':
    for name in ('bridge','renderer'):
        pid=owned(name)
        if pid:
            os.kill(pid,signal.SIGTERM)
            end=time.monotonic()+6
            while owned(name)==pid and time.monotonic()<end: time.sleep(.1)
            if owned(name)==pid:
                os.kill(pid,signal.SIGKILL)
                end=time.monotonic()+3
                while owned(name)==pid and time.monotonic()<end: time.sleep(.1)
            if owned(name)==pid: raise SystemExit(name+' did not stop')
            print(name+': stopped')
    print('Original simulation and desktop viewer remain independent.')
elif action=='status':
    print('bridge'+(': running' if owned('bridge') else ': stopped'))
    print('Robot-eye capture: integrated into the PC simulation viewer')
else: raise SystemExit('Use start, stop, or status')
