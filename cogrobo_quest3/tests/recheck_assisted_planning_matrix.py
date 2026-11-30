#!/usr/bin/env python3
"""Opt-in fresh-start matrix for real live flowers; restores the default scene.

Run with the normal Touch X adapter stopped. This restarts the simulated robot
beside other plants using existing launch options. No physical SDK is opened.
"""
import argparse,json,subprocess,sys,time
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',action='store_true')
    parser.add_argument('--wait-initial-report');args=parser.parse_args()
    if not args.run:parser.error('--run is required to restart and move the simulated robot')
    report={'passed':False,'physical_haptic_opened':False,'steps':[]}
    path=ROOT/'logs/assisted-reliability-final-matrix.json'
    def save():path.write_text(json.dumps(report,indent=2)+'\n')
    def run(name,command,filename,timeout):
        step={'name':name,'started':time.time(),'log':filename};report['steps'].append(step);save()
        with (ROOT/'logs'/filename).open('w') as log:
            child=subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=timeout)
        step.update(exit_code=child.returncode,finished=time.time());save()
        if child.returncode:raise RuntimeError(name+' failed; see '+filename)
    def script(name,filename,*arguments,timeout=500.):
        run(name,[sys.executable,'tests/'+filename,*arguments],name+'.log',timeout)
    try:
        if args.wait_initial_report:
            initial=ROOT/'logs'/args.wait_initial_report;deadline=time.monotonic()+350.
            while time.monotonic()<deadline:
                if initial.exists():
                    value=json.loads(initial.read_text())
                    if value.get('passed'):report['initial_verified_report']=str(initial);break
                    if value.get('error'):raise RuntimeError('Initial isolated-worker check failed: '+value['error'])
                time.sleep(.5)
            else:raise RuntimeError('Initial check did not complete')
        script('assisted-isolated-start-plant2','restart_assisted_test_scene.py','--x','1.05',timeout=90.)
        script('assisted-isolated-plant2','check_assisted_planning_repetition.py','--run','--rounds','2','--approach','--fresh-home',
               '--vision-name','flower_left_02_1','--cancel-phase','execution','--report','assisted-isolated-plant2.json')
        script('assisted-isolated-start-plant3','restart_assisted_test_scene.py','--x','2.0',timeout=90.)
        script('assisted-isolated-haptic-plant3','check_haptic_preparation_end_to_end.py','--run','--vision-name','flower_left_03_1',
               '--report','assisted-isolated-haptic-plant3.json')
        script('assisted-isolated-approach-plant3','check_assisted_planning_repetition.py','--run','--rounds','1','--approach',
               '--vision-name','flower_left_03_1','--report','assisted-isolated-approach-plant3.json')
        run('restore-default-stop',[sys.executable,'simulation-control.py','stop'],'assisted-isolated-default-stop.log',45.)
        run('restore-default-open',[sys.executable,'simulation-control.py','start'],'assisted-isolated-default-open.log',90.)
        script('assisted-isolated-default-final','check_assisted_planning_repetition.py','--run','--rounds','1','--approach','--fresh-home',
               '--vision-name','flower_left_01_1','--report','assisted-isolated-default-final.json')
        report['passed']=True
    except BaseException as error:report['error']=str(error)
    finally:
        save();print('PLANNING_MATRIX_RESULT',json.dumps(report),flush=True)
    if not report['passed']:raise SystemExit(1)


if __name__=='__main__':main()
