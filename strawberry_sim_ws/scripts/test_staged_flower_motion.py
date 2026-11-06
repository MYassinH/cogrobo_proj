#!/usr/bin/env python3
"""Isolated headless staged-motion fixture; never connects to the normal ROS domain."""

import json
import csv
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]


def monitor():
    import rclpy
    from rclpy.parameter import Parameter
    from std_msgs.msg import Bool, Int32, String
    from std_srvs.srv import SetBool
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from strawberry_vision_msgs.msg import FlowerDetectionArray
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time
    sys.path.insert(0, str(ROOT/'src/strawberry_greenhouse_sim/scripts'))
    from flower_geometry import rotate
    rclpy.init()
    node = rclpy.create_node("staged_flower_motion_check", parameter_overrides=[Parameter("use_sim_time", value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    state, history, targets, samples = {}, [], [], []
    def motion(message):
        data = json.loads(message.data)
        state["motion"] = data
        if not history or history[-1]["phase"] != data["phase"] or history[-1]["reason"] != data["reason"]:
            entry = {"time": time.monotonic(), "phase": data["phase"], "reason": data["reason"]}
            history.append(entry)
            print(json.dumps(entry), flush=True)
        if data.get("target"):
            targets.append(data["target"])
        if data.get("tipPosition") is not None:
            samples.append({"phase":data["phase"],"stamp":data["stamp"],"tip":data["tipPosition"],"target":data.get("target")})
    node.create_subscription(String, "/strawberry/flower_motion_state", motion, 10)
    node.create_subscription(Bool, "/strawberry/servo_ready", lambda m: state.update(servo=m.data), 10)
    node.create_subscription(Bool, "/strawberry/flower_scene_ready", lambda m: state.update(scene=m.data), 10)
    node.create_subscription(FlowerDetectionArray, "/flower_vision/flowers", lambda m: state.update(flowers=m), 10)
    select = node.create_publisher(Int32, "/flower_vision/select_id", 10)
    head = node.create_publisher(JointTrajectory, "/head_controller/joint_trajectory", 10)
    service = node.create_client(SetBool, "/strawberry/enable_flower_control")
    def wait(predicate, seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if predicate():
                return True
        return False
    def mode(enabled):
        assert service.wait_for_service(timeout_sec=5)
        future = service.call_async(SetBool.Request(data=enabled))
        assert wait(future.done, 5)
        assert future.result().success
    result = {"passed":False, "phases":history}
    try:
        assert wait(lambda: state.get("servo") and state.get("scene") and state.get("motion",{}).get("target"), 75), "Startup did not become ready"
        mode(False)
        candidates = [flower for flower in state["flowers"].flowers if flower.hits >= 5
                      and flower.pose_quality >= .2 and flower.confidence >= .5]
        chosen = max(candidates, key=lambda flower: flower.contact_pose.position.z)
        select.publish(Int32(data=chosen.id))
        assert wait(lambda: (state.get("motion",{}).get("target") or {}).get("id") == chosen.id, 5)
        targets.clear(); samples.clear()  # Lock stability begins after explicit selection.
        mode(True)
        assert wait(lambda: state.get("motion",{}).get("phase") in ("positioning","aligning","approaching","blocked","reached"), 45), "No first execution stage"
        assert state["motion"]["phase"] != "blocked", state["motion"]["reason"]
        # Explicit stop while a trajectory owns the arm, then restart the same lock.
        mode(False)
        assert wait(lambda: not state.get("motion",{}).get("trajectoryActive",True) and state.get("servo"), 12), "Cancellation failed to restore Servo"
        result["cancel_and_resume"] = True
        mode(True)
        deadline = time.monotonic()+240
        camera_turned = False
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            data = state.get("motion",{})
            if data.get("phase") == "approaching" and not camera_turned:
                command = JointTrajectory(joint_names=["head_1_joint","head_2_joint"])
                point = JointTrajectoryPoint(positions=[1.,0.])
                point.time_from_start.sec = 2
                command.points = [point]
                head.publish(command)
                camera_turned = True
            if data.get("phase") in ("blocked", "reached"):
                break
        data = state["motion"]
        result["final"] = data
        result["camera_turned_away"] = camera_turned
        assert data["phase"] == "reached", data["reason"]
        assert wait(lambda: not state["motion"]["trajectoryActive"] and state.get("servo"), 10), "Servo ownership was not released"
        reference = targets[0]
        assert all(t["position"] == reference["position"] and t["normal"] == reference["normal"] for t in targets), "Locked geometry moved"
        assert data["distanceToFlower"] <= .003
        assert data['tipFrame'] == 'flower_contact_tip'
        # Independently verify the physical finger-front plane from gripper_link,
        # rather than trusting the controller's reported control-point distance.
        assert wait(lambda: buffer.can_transform('gazebo_world','gripper_link',Time()), 5)
        tf = buffer.lookup_transform('gazebo_world','gripper_link',Time()).transform
        q = (tf.rotation.x,tf.rotation.y,tf.rotation.z,tf.rotation.w)
        offset = rotate(q,(0.,0.,-.22875))
        actual_tip = [a+b for a,b in zip((tf.translation.x,tf.translation.y,tf.translation.z),offset)]
        target = data['target']
        result['finger_front_error_m'] = math.dist(actual_tip,target['position'])
        result['reported_tip_vs_finger_front_m'] = math.dist(actual_tip,data['tipPosition'])
        inward = rotate(q,(0.,0.,-1.))
        result['finger_axis_error_deg'] = math.degrees(math.acos(max(-1.,min(1.,-sum(a*b for a,b in zip(inward,target['normal']))))))
        assert result['finger_front_error_m'] <= .003, 'Physical finger fronts missed the locked flower'
        assert result['reported_tip_vs_finger_front_m'] < .001, 'Reported tip does not match physical finger geometry'
        assert result['finger_axis_error_deg'] < 4., 'Physical fingers do not point inward along the flower normal'
        with (ROOT/'src/strawberry_flower_vision/data/flower_ground_truth_mesh.csv').open() as stream:
            truth = list(csv.DictReader(stream))
        nearest = min(truth,key=lambda f: math.dist(actual_tip,[float(f[a]) for a in ('x','y','z')]))
        result['mesh_flower'] = nearest['name']
        result['finger_front_vs_mesh_center_m'] = math.dist(actual_tip,[float(nearest[a]) for a in ('x','y','z')])
        assert result['finger_front_vs_mesh_center_m'] < .015, 'Finger fronts missed independent mesh centre by over 15 mm'
        assert camera_turned, "Final approach never ran"
        chosen_tracks = [flower for flower in state.get("flowers",FlowerDetectionArray()).flowers if flower.id == chosen.id]
        result["last_detection_age_s"] = (node.get_clock().now().nanoseconds/1e9-chosen_tracks[0].last_seen) if chosen_tracks else None
        assert not chosen_tracks or result["last_detection_age_s"] > 1., "Occlusion test did not lose the target observation"
        alignment_errors = [math.dist(sample["tip"], sample["target"]["standoff"]) for sample in samples
                            if sample["phase"] == "aligning" and sample["target"]]
        result["max_alignment_tip_drift_m"] = max(alignment_errors,default=0.)
        assert result["max_alignment_tip_drift_m"] < .008, "Contact tip moved during alignment"
        lateral, speeds = [], []
        for sample in samples:
            if sample["phase"] != "approaching" or not sample["target"]:
                continue
            target = sample["target"]
            delta = [a-b for a,b in zip(sample["tip"],target["position"])]
            axial = sum(a*b for a,b in zip(delta,target["normal"]))
            lateral.append(math.sqrt(sum((a-axial*b)**2 for a,b in zip(delta,target["normal"]))))
        for a,b in zip(samples,samples[1:]):
            if a["phase"] == b["phase"] == "approaching" and b["stamp"]-a["stamp"] > .02:
                speeds.append(math.dist(a["tip"],b["tip"])/(b["stamp"]-a["stamp"]))
        result["max_approach_lateral_error_m"] = max(lateral,default=0.)
        result["max_sampled_approach_speed_mps"] = max(speeds,default=0.)
        assert result["max_approach_lateral_error_m"] < .005, "Final approach left the locked normal line"
        assert result["max_sampled_approach_speed_mps"] < .008, "Final approach exceeded slow-motion bound"
        result["passed"] = True
    except Exception as error:
        result["error"] = str(error)
    finally:
        if service.service_is_ready():
            try:
                mode(False)
                wait(lambda: not state.get("motion",{}).get("trajectoryActive",True), 10)
            except Exception:
                pass
        (ROOT/"run/staged-motion-result.json").write_text(json.dumps(result,indent=2)+"\n")
        print(json.dumps(result,indent=2),flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if result["passed"] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start-y', type=float, default=.75)
    args = parser.parse_args()
    env = dict(os.environ, ROS_DOMAIN_ID="93", GAZEBO_MASTER_URI="http://127.0.0.1:11365",
               ROS_LOG_DIR=str(ROOT/"run/ros_logs"))
    with (ROOT/"run/staged-gazebo.log").open("w") as output:
        launch = subprocess.Popen(["ros2","launch","strawberry_greenhouse_sim","strawberry_tiago.launch.py",
            "gzclient:=False","vr_bridge:=False",f"start_y:={args.start_y}"],cwd=ROOT,env=env,
            stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            return subprocess.run([sys.executable,__file__,"--monitor"],cwd=ROOT,env=env,timeout=360).returncode
        finally:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=25)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid,signal.SIGTERM)
                launch.wait(timeout=10)


if __name__ == "__main__":
    if "--monitor" in sys.argv:
        if os.environ.get("ROS_DOMAIN_ID") != "93":
            raise SystemExit("This fixture only runs in isolated ROS domain 93")
        raise SystemExit(monitor())
    raise SystemExit(main())
