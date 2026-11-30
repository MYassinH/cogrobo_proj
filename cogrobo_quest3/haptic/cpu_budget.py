"""Reversible CPU allocation for the owned simulator and haptic adapter."""
import json
import os
from pathlib import Path


def _started(task):
    return task.joinpath('stat').read_text().rsplit(')',1)[1].split()[19]


def restore(root):
    path=Path(root)/'logs/touchx-cpu-allocation.json'
    if not path.exists():return 0
    state=json.loads(path.read_text());restored=0
    for item in state.get('threads',[]):
        task=Path('/proc')/str(item['pid'])/'task'/str(item['tid'])
        try:
            if task.stat().st_uid==os.getuid() and _started(task)==item['started']:
                os.sched_setaffinity(item['tid'],item['original']);restored+=1
        except (OSError,ValueError):pass
    # Threads created after allocation inherit their parent's restricted mask.
    for item in state.get('processes',[]):
        process=Path('/proc')/str(item['pid'])
        try:
            if process.stat().st_uid!=os.getuid() or _started(process)!=item['started']:continue
            for task in process.joinpath('task').iterdir():
                if int(task.name) in state.get('original_tids',[]):continue
                try:os.sched_setaffinity(int(task.name),item['original']);restored+=1
                except OSError:pass
        except (OSError,ValueError):pass
    valid_groups=set()
    for item in state.get('processes',[]):
        if item['pid'] not in state.get('groups',[]):continue
        process=Path('/proc')/str(item['pid'])
        try:
            if _started(process)==item['started']:valid_groups.add(item['pid'])
        except OSError:pass
    original_pids={item['pid'] for item in state.get('processes',[])}
    for process in Path('/proc').iterdir():
        if not process.name.isdigit() or int(process.name) in original_pids:continue
        try:
            if process.stat().st_uid!=os.getuid() or os.getpgid(int(process.name)) not in valid_groups:continue
            for task in process.joinpath('task').iterdir():
                tid=int(task.name)
                try:
                    if sorted(os.sched_getaffinity(tid))==state.get('simulation_cpus'):
                        os.sched_setaffinity(tid,state['original_cpus']);restored+=1
                except OSError:pass
        except (OSError,ValueError):pass
    path.unlink(missing_ok=True)
    return restored


def reserve(root,bridge_pid):
    root=Path(root);path=root/'logs/touchx-cpu-allocation.json'
    bridge=Path('/proc')/str(bridge_pid)
    if path.exists():
        state=json.loads(path.read_text())
        if state.get('bridge_pid')==bridge_pid and state.get('bridge_started')==_started(bridge):return state
        restore(root)
    available=sorted(os.sched_getaffinity(0))
    if len(available)<6:return None
    control=available[:2];simulation=available[2:]
    workspace=Path.home()/'cogrobo_proj/strawberry_sim_ws'
    viewer=workspace/'run/unity-player/StrawberryPreview.x86_64'
    groups=set();processes=[]
    for process in Path('/proc').iterdir():
        if not process.name.isdigit():continue
        try:
            if process.stat().st_uid!=os.getuid():continue
            args=[os.fsdecode(a) for a in process.joinpath('cmdline').read_bytes().split(b'\0') if a]
            env=process.joinpath('environ').read_bytes().split(b'\0')
            if ('strawberry_tiago.launch.py' in args and
                    os.fsencode('ROS_LOG_DIR='+str(workspace/'run/ros_logs')) in env and
                    any(Path(a).name=='ros2' for a in args[:2])):
                groups.add(os.getpgid(int(process.name)))
            processes.append((process,args))
        except (OSError,ValueError):pass
    state={'bridge_pid':bridge_pid,'bridge_started':_started(bridge),'control_cpus':control,
           'simulation_cpus':simulation,'original_cpus':available,'groups':sorted(groups),
           'threads':[],'processes':[],'original_tids':[]}
    for process,args in processes:
        pid=int(process.name)
        try:
            if pid==bridge_pid:desired=control
            elif os.getpgid(pid) in groups or (args and args[0]==str(viewer)):desired=simulation
            else:continue
            original=sorted(os.sched_getaffinity(pid))
            state['processes'].append({'pid':pid,'started':_started(process),'original':original})
            for task in process.joinpath('task').iterdir():
                tid=int(task.name)
                try:
                    item={'pid':pid,'tid':tid,'started':_started(task),'original':sorted(os.sched_getaffinity(tid))}
                    os.sched_setaffinity(tid,desired)
                    state['threads'].append(item);state['original_tids'].append(tid)
                except (OSError,ValueError):pass
        except (OSError,ValueError):pass
    path.write_text(json.dumps(state,indent=2)+'\n')
    return state
