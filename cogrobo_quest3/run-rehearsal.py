#!/usr/bin/env python3
from pathlib import Path
import json
import shutil
import subprocess
import time

root=Path(__file__).resolve().parent
pairing=Path.home()/'.config/cogrobo-quest3/quest-connection.json'
player=root/'Unity/Builds/Rehearsal/QuestRehearsal.x86_64'
if not pairing.exists() or not player.exists():
    raise SystemExit('Run the prepared build and bridge setup first. See the Quest guide.')
destination=Path.home()/'.config/unity3d/Cogrobo/TIAGo Quest Robot Eye'
destination.mkdir(parents=True,exist_ok=True)
shutil.copy2(pairing,destination/'quest-connection.json')
bridge=subprocess.Popen(['bash',str(root/'run-bridge.sh')])
try:
    time.sleep(2)
    if bridge.poll() is not None:
        raise SystemExit('Another bridge is already using the port. Stop it before read-only rehearsal.')
    subprocess.run([str(player),'-screen-width','1280','-screen-height','800','-screen-fullscreen','0',
                    '-logFile',str(root/'logs/rehearsal.log')],check=True)
finally:
    bridge.terminate()
    try: bridge.wait(timeout=5)
    except subprocess.TimeoutExpired: bridge.kill()
