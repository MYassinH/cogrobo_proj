"""Collect measured final-run evidence; refuses incomplete or failed checks."""
import csv,hashlib,json,re
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1];logs=ROOT/'logs'
def load(name):return json.loads((logs/name).read_text())
matrix=load('assisted-reliability-final-matrix.json');assert matrix['passed'],'Final matrix did not pass'
health=load('assisted-reliability-final-health.json');assert health['passed'],'Final health did not pass'
actor_names=['assisted-reliability-original-start-final.json','assisted-isolated-plant2.json',
             'assisted-isolated-approach-plant3.json','assisted-isolated-default-final.json']
actors=[load(name) for name in actor_names]
assert all(d['passed'] and not d.get('error') for d in actors)
host=load('assisted-isolated-haptic-plant3.json');assert host['passed']
unit_log=logs/'assisted-reliability-regressions-final.log';text=unit_log.read_text()
match=re.search(r'(\d+) passed(?:, (\d+) skipped)?',text);assert match and not re.search(r'\d+ failed|ERROR collecting',text)
before=load('assisted-reliability-before-hashes.json')
changed=[name for name,digest in before.items() if not Path(name).exists() or hashlib.sha256(Path(name).read_bytes()).hexdigest()!=digest]
assert not changed,'Protected integration changed: '+str(changed)
truth=list(csv.DictReader((Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_flower_vision/data/flower_ground_truth_mesh.csv').open()))
truth={row['name']:[float(row[k]) for k in ('x','y','z')] for row in truth}
import math
flower_checks=[]
for name,value in zip(actor_names,actors):
    expected=value['target_source']['expected_flower_name'];position=value['runs'][0]['target']['position']
    error=math.dist(position,truth[expected]);assert error<.03
    flower_checks.append({'report':name,'live_flower':expected,'position':position,'matched_mesh_distance_m':error})
expected=host['target_source']['expected_flower_name'];error=math.dist(host['target']['position'],truth[expected]);assert error<.03
flower_checks.append({'report':'assisted-isolated-haptic-plant3.json','live_flower':expected,'position':host['target']['position'],'matched_mesh_distance_m':error})
runs=[run for value in actors for run in value['runs']]
assert all(run['passed'] and run.get('approach_complete') for run in runs)
assert all(a['passed'] and a['toggle_off_stops'] and a['button_release_kept_active'] for a in host['activations'])
assert all(value['limits']=={'line_tolerance':.025,'contact_margin':.002} for value in actors)
cancellations=[value['cancellation'] for value in actors if 'cancellation' in value]
assert {c['phase'] for c in cancellations}=={'planning','execution'}
assert all(c['passed'] and c['cancelled_session_replay_ignored'] for c in cancellations)
samples=[]
for name in actor_names:
    path=(logs/name).with_suffix('.samples.jsonl')
    samples.extend(json.loads(line) for line in path.read_text().splitlines() if line)
minimum=min(v['axial_m'] for v in samples);maximum=max(v['radial_m'] for v in samples)
assert minimum>=.0019 and maximum<=.0251
report={'passed':True,'date':'2026-11-17','validation_scope':'Actual simulator, live detected flowers, software Touch X input; physical SDK unopened',
    'distinct_live_flowers':len({v['live_flower'] for v in flower_checks}),'flower_checks':flower_checks,
    'fresh_start_scenarios':4,'successful_activations':len(runs)+len(host['activations']),
    'approach_endpoint_checks':len(runs),'nontrivial_inward_approaches':sum(run['approach_seconds']>1. for run in runs),
    'cancellation_checks':cancellations,'minimum_measured_approach_clearance_m':minimum,'maximum_measured_approach_radius_m':maximum,
    'maximum_measured_approach_normal_error_deg':max(v['normal_error_deg'] for v in samples),
    'maximum_actor_heartbeat_gap_s':max(d['stability_metrics']['maximum_motion_heartbeat_gap_s'] for d in actors),
    'maximum_actor_pose_age_sim_s':max(d['stability_metrics']['maximum_checked_pose_age_sim_s'] for d in actors),
    'unit_regressions':{'passed':int(match.group(1)),'skipped':int(match.group(2) or 0),'log':str(unit_log)},
    'protected_integrations':{'files_checked':len(before),'changed':changed},'physical_haptic_opened':False,'real_haptic_force_retested':False,
    'final_health':health,'final_matrix':str(logs/'assisted-reliability-final-matrix.json'),
    'resolved_failures':[{'case':'first-activation callback stall','previous_report':'assisted-reliability-session2-before-heartbeat-fix.json','fix':'Load planning dependencies before accepting motion'},
        {'case':'pose freshness lost during numerical IK','previous_report':'assisted-reliability-original-start-before-isolation.json','fix':'Use spawned numeric process with cancellation generations'}],
    'reachability_limit':'Finite tests are not a guarantee for every pose. Targets without a collision-checked normal approach retain the original limits and ask for base repositioning.',
    'incremental_patch':str(ROOT/'haptic/planner-reliability.patch')}
(logs/'assisted-planning-reliability-20261117.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
