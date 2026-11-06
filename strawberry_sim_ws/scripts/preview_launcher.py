#!/usr/bin/env python3
"""Two-command desktop workflow; reuses the current greenhouse and Unity Editor."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import uuid

ROOT = Path(__file__).resolve().parent.parent
RUN = ROOT / 'run'
RUN.mkdir(exist_ok=True)


def processes():
    for item in Path('/proc').iterdir():
        if not item.name.isdigit():
            continue
        try:
            if item.stat().st_uid != os.getuid():
                continue
            args = (item / 'cmdline').read_bytes().decode(errors='replace').split('\0')[:-1]
            comm = (item / 'comm').read_text().strip()
            yield int(item.name), comm, args
        except (OSError, ValueError):
            continue


def bridge_pid():
    path = Path(tempfile.gettempdir()) / f'strawberry-vr-{os.getuid()}-127.0.0.1-15045.lock'
    try:
        with path.open('r+') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return None
            except BlockingIOError:
                pid = int(lock.read().strip())
                for candidate, _, args in processes():
                    if candidate == pid and any(a.endswith('/vr_state_bridge.py') for a in args):
                        return pid
    except (OSError, ValueError):
        pass
    return None


def detached(args, log, env=None):
    with (RUN / log).open('ab') as output:
        return subprocess.Popen(args, cwd=ROOT, stdin=subprocess.DEVNULL,
                                stdout=output, stderr=subprocess.STDOUT, start_new_session=True, env=env)


def gazebo(headless, launch_args):
    servers = [(pid, args) for pid, comm, args in processes() if comm == 'gzserver']
    if not servers:
        # A bridge may have outlived a previous simulation; discard its old TF buffer.
        old = bridge_pid()
        if old:
            os.kill(old, signal.SIGINT)
            for _ in range(50):
                if not bridge_pid():
                    break
                time.sleep(.1)
            if bridge_pid():
                raise RuntimeError('Previous pose bridge did not stop; see its terminal.')
        os.execv(str(ROOT / 'sim.sh'), [str(ROOT / 'sim.sh'), 'launch',
                   'vr_bridge:=True', f'gzclient:={not headless}', *launch_args])
    if not all(any('strawberry_greenhouse.world' in a for a in args) for _, args in servers):
        raise RuntimeError('Another Gazebo world is running; stop it before starting the greenhouse.')
    if len(servers) != 1:
        raise RuntimeError('Multiple Gazebo servers are running; stop the extra simulation first.')
    if not bridge_pid():
        child = detached([str(ROOT / 'sim.sh'), 'vr-bridge'], 'preview-bridge.log')
        for _ in range(100):
            if bridge_pid():
                break
            if child.poll() is not None:
                raise RuntimeError('Bridge could not start; see run/preview-bridge.log.')
            time.sleep(.1)
        if not bridge_pid():
            raise RuntimeError('Bridge startup timed out; see run/preview-bridge.log.')
    if not headless and not any(comm == 'gzclient' for _, comm, _ in processes()):
        detached([str(ROOT / 'sim.sh'), 'gui'], 'preview-gui.log')
    print('Using the running greenhouse and its single live bridge.')
    if headless:
        if any(comm == 'gzclient' for _, comm, _ in processes()):
            print('An existing Gazebo window is still open; --headless does not close it.')
        print('Control TIAGo in Unity: enable controls [C], arrows for base, I/K J/L U/O for arm.')


def editor_info(project):
    version = next(line.split(':', 1)[1].strip() for line in
                   (project / 'ProjectSettings/ProjectVersion.txt').read_text().splitlines()
                   if line.startswith('m_EditorVersion:'))
    editor = Path.home() / 'Unity/Hub/Editor' / version / 'Editor/Unity'
    if not editor.is_file():
        raise RuntimeError(f'Unity Editor {version} was not found at {editor}.')
    running = False
    for _, comm, args in processes():
        if comm == 'Unity':
            running |= any(value.lower() == '-projectpath' and Path(args[i+1]).resolve() == project
                           for i, value in enumerate(args[:-1]))
    return editor, running


def unity(use_editor=False):
    project = ROOT / 'vr_preview'
    player = RUN / 'unity-player/StrawberryPreview.x86_64'
    if any(args and Path(args[0]).resolve() == player for _, _, args in processes()):
        print('The Unity viewer is already open. Switch to it with Alt+Tab.')
        return
    editor, running = editor_info(project)
    # Unity/ROS do not need to load each other's native libraries.
    env = dict(os.environ)
    for name in ['LD_LIBRARY_PATH', 'PYTHONPATH', 'AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH']:
        env.pop(name, None)
    if use_editor:
        (RUN / 'unity-play.request').write_text(uuid.uuid4().hex)
        if not running:
            detached([str(editor), '-projectPath', str(project), '-logFile', str(RUN/'unity-editor.log')], 'unity-open.log', env)
        print('Opening the Editor in Play mode. Use the standalone viewer for keyboard robot control.')
        return
    (RUN / 'unity-play.request').unlink(missing_ok=True)
    sources = [p for folder in ['Assets','Packages','ProjectSettings'] for p in (project/folder).rglob('*') if p.is_file()]
    rebuild = not player.is_file() or any(p.stat().st_mtime_ns > player.stat().st_mtime_ns for p in sources)
    if rebuild:
        print('Building the standalone Unity viewer; see run/unity-editor.log.', flush=True)
        if running:
            token = uuid.uuid4().hex
            (RUN / 'unity-build.request').write_text(token)
            deadline = time.monotonic() + 300
            while time.monotonic() < deadline:
                try:
                    result = json.loads((RUN / 'unity-build.result.json').read_text())
                    if result.get('token') == token:
                        if not result.get('success'):
                            raise RuntimeError('Unity build failed: ' + result.get('error', 'unknown error'))
                        break
                except (FileNotFoundError, json.JSONDecodeError):
                    pass
                time.sleep(.25)
            else:
                (RUN / 'unity-build.request').unlink(missing_ok=True)
                raise RuntimeError('Editor did not finish the build. Check its Console and run ./sim.sh unity again.')
        else:
            env['STRAWBERRY_UNITY_BUILD'] = str(player)
            build = detached([str(editor), '-batchmode', '-quit', '-projectPath', str(project),
                              '-executeMethod', 'BuildPreviewPlayer.Build', '-logFile', str(RUN/'unity-editor.log')], 'unity-build.log', env)
            try:
                code = build.wait(timeout=300)
            except subprocess.TimeoutExpired:
                build.terminate()
                raise RuntimeError('Unity build timed out; see run/unity-editor.log.')
            if code or not player.is_file():
                raise RuntimeError('Unity build failed; see run/unity-editor.log.')
    # Only one process may receive poses. Stop the Editor's Play session first.
    if running:
        (RUN / 'unity-stop.request').write_text('stop')
    deadline = time.monotonic() + 20
    while True:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            try:
                probe.bind(('127.0.0.1',15045))
                break
            except OSError:
                if time.monotonic() >= deadline:
                    raise RuntimeError('The pose port is still in use. Stop Play in the Editor, then run ./sim.sh unity again.')
                time.sleep(.1)
    detached([str(player), '-screen-width', '1280', '-screen-height', '800', '-screen-fullscreen', '0',
              '-logFile', str(RUN/'unity-player.log')], 'unity-player-stdout.log', env)
    print('Unity viewer opened. Click it, C: robot controls, arrows: base, I/K J/L U/O: arm, R: robot eyes.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    g = sub.add_parser('gazebo')
    g.add_argument('--headless', action='store_true', help='No Gazebo window; control from Unity')
    g.add_argument('launch_args', nargs='*')
    u = sub.add_parser('unity')
    u.add_argument('--editor', action='store_true', help='Open the Editor instead of the standalone viewer')
    args = parser.parse_args()
    try:
        # Serialize check-and-start to avoid two simultaneous invocations creating duplicates.
        with (RUN / 'preview-start.lock').open('a+') as guard:
            fcntl.flock(guard, fcntl.LOCK_EX)
            if args.command == 'gazebo':
                gazebo(args.headless, args.launch_args)
            else:
                unity(args.editor)
    except (RuntimeError, OSError) as error:
        parser.exit(1, str(error) + '\n')

if __name__ == '__main__':
    main()
