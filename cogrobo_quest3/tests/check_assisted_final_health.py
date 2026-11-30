#!/usr/bin/env python3
"""Read-only final stability and shutdown-leak check after the matrix."""
import json,math,os,time
from pathlib import Path
import rclpy
from std_msgs.msg import String,Bool
from sensor_msgs.msg import JointState
import sys
sys.path.insert(0,str(Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'))
from flower_posture import ArmPosture
from flower_geometry import rotate
import numpy as np

root=Path(__file__).resolve().parents[1]
rclpy.init(args=['--ros-args','-p','use_sim_time:=true']);node=rclpy.create_node('verify_assisted_final_stability')
motion=[];mode={};assistance={};servo={};joints={};arrivals=[];ages=[]
def received(message):
    value=json.loads(message.data)
    if value.get('target') and value.get('tipPosition'):
        motion.append(value);arrivals.append(time.monotonic())
        ages.append(node.get_clock().now().nanoseconds/1e9-value['poseStamp'])
node.create_subscription(String,'/strawberry/flower_motion_state',received,30)
node.create_subscription(String,'/strawberry/control_mode',lambda m:mode.update(json.loads(m.data)),10)
node.create_subscription(String,'/strawberry/assisted_state',lambda m:assistance.update(json.loads(m.data)),10)
node.create_subscription(Bool,'/strawberry/servo_ready',lambda m:servo.update(ready=m.data),10)
node.create_subscription(JointState,'/joint_states',lambda m:joints.update(zip(m.name,m.position)),10)
end=time.monotonic()+3.
while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
motion.clear();arrivals.clear();ages.clear()
end=time.monotonic()+15.
while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
assert len(motion)>40,'Final state was not continuously received'
assert mode.get('mode')=='assisted' and not mode.get('pending'),'Final mode is not Assisted'
assert not assistance.get('active') and all(not m.get('trajectoryActive') for m in motion),'A movement command is still active'
assert servo.get('ready'),'Servo was not restored'
last=motion[-1];drift=max(math.dist(m['tipPosition'],last['tipPosition']) for m in motion)
assert drift<.0005,'Final pose is drifting'
assert max(ages)<.5 and min(ages)>-.1,'Final actual pose was stale'
gap=max(b-a for a,b in zip(arrivals,arrivals[1:]));assert gap<.6,'Final heartbeat is unstable'
target=last['target'];assert math.dist(target['position'],(.1389,1.3699,.6868))<.03,'Default starting flower was not restored'
delta=np.asarray(last['tipPosition'])-np.asarray(target['position']);normal=np.asarray(target['normal'])
axial=float(delta@normal);radial=float(np.linalg.norm(delta-axial*normal))
angle=math.degrees(math.acos(max(-1.,min(1.,-sum(a*b for a,b in zip(rotate(last['toolRotation'],(1.,0.,0.)),normal))))))
assert .0019<=axial<=.003 and radial<.002 and angle<3.5,'Final normal approach endpoint is outside the verified tolerances'
model=ArmPosture((Path.home()/'cogrobo_proj/strawberry_sim_ws/vr_preview/robot_description.urdf').read_text())
margin=float(np.min(model.margins(np.asarray([joints[n] for n in model.names]))));assert margin>=0.,'Final joints outside Assisted posture bounds'
backend=[];viewers=[];controllers=[];workers=[]
for path in Path('/proc').iterdir():
    if not path.name.isdigit():continue
    try:
        args=path.joinpath('cmdline').read_bytes().split(b'\0');pid=int(path.name)
        if not args or not args[0]:continue
        if b'strawberry_tiago.launch.py' in args and any(Path(os.fsdecode(a)).name=='ros2' for a in args[:2]):backend.append(pid)
        if args[0].endswith(b'/unity-player/StrawberryPreview.x86_64'):viewers.append(pid)
        if len(args)>1 and args[1].endswith(b'/strawberry_greenhouse_sim/flower_motion_controller.py'):controllers.append(pid)
        if any(b'multiprocessing.spawn' in a or b'multiprocessing.resource_tracker' in a for a in args[1:]):
            env=path.joinpath('environ').read_bytes().split(b'\0')
            if b'ROS_LOG_DIR=/home/nurchools/cogrobo_proj/strawberry_sim_ws/run/ros_logs' in env:
                workers.append({'pid':pid,'group':os.getpgid(pid)})
    except (OSError,ValueError):pass
assert len(backend)==len(viewers)==len(controllers)==1,'Duplicate or missing simulation/viewer/controller'
assert all(w['group']==os.getpgid(backend[0]) for w in workers),'A worker outlived its previous simulation session'
report={'passed':True,'mode':mode,'samples':len(motion),'maximum_pose_age_sim_s':max(ages),'maximum_heartbeat_gap_s':gap,
        'stationary_tip_drift_m':drift,'axial_distance_m':axial,'radial_error_m':radial,'normal_error_deg':angle,
        'actual_joint_margin_beyond_assisted_bounds_rad':margin,'backend_pids':backend,'viewer_pids':viewers,
        'motion_controller_pids':controllers,'owned_workers':workers,'orphan_workers':False,'commands_released':True,'servo_ready':True}
(root/'logs/assisted-reliability-final-health.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2));node.destroy_node();rclpy.shutdown()
