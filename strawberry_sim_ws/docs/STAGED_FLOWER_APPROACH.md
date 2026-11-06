# Staged flower approach — 2026-11-02

## Current behavior

The selected-vision controller now follows a locked flower target through **positioning → alignment → inward approach → reached**. Camera/demo mode retains the earlier position-only Servo controller. A separate motion state reports the current stage and reason; a successful enable service response means the mode was selected, not that every planned stage can be executed.

The guidance is two segments: live contact tip to stand-off, then stand-off to the flower centre along the frozen inward normal. Blue is the connector; green is the normal segment. The active segment is highlighted. During the inward stage the live highlighted line connects the contact tip directly to the flower. The Unity Stop button and Space disable the automatic mode and restore manual control once execution has stopped.

The default near-flower spawn changed from `(0.10, 0.50, 90°)` to **`(0.10, 0.75, 90°)`**, the closer base pose used for staged approach. This changes robot placement, not plant/world geometry. An explicit `start_y:=0.5` retains the earlier placement. The default startup torso lift is now **0.25 m** (`home_torso_m`), because the physical finger fronts need a higher shoulder to align at the 15 cm stand-off. The previous 0.15 m lift could reach contact but could not reach the aligned stand-off with the corrected TCP. The torso is homed before automatic control and remains fixed during approach. Automatic base repositioning is not implemented; the seven-joint arm must be able to reach both the stand-off and aligned contact pose.

## Why this is preferable to following a single line

The stand-off gives a place to orient before entering the flower. A complete collision-checked Cartesian connector is preferred; if it is incomplete, OMPL can plan a different joint-space connector to the same goal. Its goal constrains the fingertip itself within 1.5 mm, so wrist orientation tolerance cannot displace the long tool endpoint. That fallback may curve, so the first straight display segment is a goal guide, not a promise that a collision-aware fallback follows exactly the same line.

Alignment is planned while keeping the contact tip at the stand-off. The wrist moves around that point according to the tool offset. The shortest pointing-axis rotation is tried first; alternative free rolls around the same normal are tried if needed. Every incomplete alignment or final Cartesian path is rejected, never executed partially.

The final leg is a straight Cartesian segment with fixed orientation. The outward flower normal is +Z of the detected contact pose; the tool's +X pointing axis is aligned with **-normal**. This structure separates a general positioning problem from the constrained final approach. MoveIt's [Cartesian interpolation documentation](https://moveit.picknik.ai/humble/api/html/classmoveit_1_1core_1_1CartesianInterpolator.html) describes how IK/joint-jump failures truncate a path; the controller requires complete paths before executing. The earlier local [Servo approach](https://moveit.picknik.ai/humble/doc/examples/realtime_servo/realtime_servo_tutorial.html) could stop at a singularity without finding another arm posture.

## Model reference and timing

The control point is **`flower_contact_tip`**, the midpoint of the PAL gripper finger fronts. The installed visual mesh's foremost z is -0.21875 m in each finger link; the finger joint contributes -0.01 m in `gripper_link`. Relative to the grasp frame at z=-0.13 m, that is **0.09875 m farther forward**, or approximately **0.23995 m along arm_tool_link +X**. The controller composes live wrist-to-grasp TF with this measured offset, and publishes a distinct static contact-tip frame. `tip_reference_frame` defaults to `gripper_grasping_frame`, `tip_offset_xyz` to `[0.09875, 0, 0]`, and `tip_frame` to `flower_contact_tip`. This is a geometric simulated finger-front reference, not real pollination-tool calibration.

MoveIt FK requests use the known URDF grasp link and apply the same offset to every returned pose. Querying FK for a TF-only frame would fail. The Unity tool ball, line start and distance display all use the reported contact-tip position; vision mode hides these when no contact-tip position is available rather than substituting the wrist.

Defaults are 0.15 m stand-off, 0.03 m/s positioning, 0.005 m/s final approach and 0.003 m final position tolerance. MoveIt creates the joint timing profile. `/compute_fk` evaluates the actual contact-tip pose at each trajectory sample; one uniform time scale then bounds sampled contact-tip translation and rotation with a 25% margin, while preserving the original velocity/acceleration profile. It never speeds a trajectory up. At most four FK requests are outstanding, avoiding ROS service queue overflow.

## Locking, occlusion and frames

Acquisition requires a recent observation, at least five hits, confidence >=0.5, pose quality >=0.2 and consistent position/normal/stand-off geometry. The accepted contact pose, normal, ID and original observation timestamp are copied into an immutable `LockedFlower` in `gazebo_world`.

That lock remains fixed while the arm moves, the camera is occluded, a leaf changes depth, or the live selector rejects the track. No new observation timestamp is fabricated. Depth-cylinder blockage is advisory for acquisition; it does not move a locked goal. Actual trajectory collision validity is checked by MoveIt against the robot and raised-bed collision scene. Plants/flowers have no collision geometry in this simulation.

World coordinates do not change when the base moves. Current robot TF provides the relative pose. Driving is allowed while automatic motion is disabled, but base movement greater than 1 cm or 0.02 rad during planned arm execution cancels the motion: the preplanned base-frame path is then invalid. A simulation-clock reset clears the target lock. Explicitly changing selection cancels the active attempt; use Auto then reselect to replace an old lock. Each automatic attempt has a 180 s timeout and must be explicitly re-enabled after a stop.

## Exclusive arm ownership and cancellation

Manual Servo and planned trajectories must never compete. The controller publishes a session/goal ownership state and waits for the command gate's matching acknowledgment before pausing Servo and before executing each goal. During ownership, the gate rejects manual Cartesian arm input; the Unity receiver also suppresses manual robot commands. After cancellation or completion, Servo is restarted before ownership is released.

The gate independently watches a 0.6 s wall-time heartbeat. If the controller disappears, it cancels the exact owned execution UUID and sends MoveIt's `stop` execution event. It remains locked rather than falling back to an uncontrolled manual handoff. A restarted controller cannot release another session's unfinished goal or inherit a previously enabled mode and start moving.

Testing found that this installed MoveIt ExecuteTrajectory action could accept a cancel request without physically stopping the trajectory. The controller therefore also uses the documented [trajectory execution stop event](https://moveit.picknik.ai/humble/api/html/classtrajectory__execution__manager_1_1TrajectoryExecutionManager.html), repeating it while cancellation is pending. Servo/manual ownership is not restored until the action result is terminal.

## Operator commands

The interface now supports Manual, Assisted and Autonomous modes using M. Choose Autonomous and click Start for this planned sequence; Assisted uses the separate cursor-plane/Z/X Servo controller described in [ASSISTED_CONTROL.md](ASSISTED_CONTROL.md).

Close the old Unity viewer and stop the old simulator before using the rebuilt code. From `strawberry_sim_ws`, in separate terminals:

```bash
./sim.sh gazebo --headless
./sim.sh unity
```

Press T to see target markers, click a flower or press Tab, then enable from a sourced terminal:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /strawberry/enable_flower_control std_srvs/srv/SetBool '{data: true}'
```

Use Space/the Stop approach button, or call the same service with `{data: false}`, to cancel. Disable then re-enable to retry; repeated true calls do not reset a stopped attempt. Inspect the reason in Unity or with:

```bash
ros2 topic echo /strawberry/flower_motion_state --once
```

## Repeatable checks

```bash
./sim.sh build
./sim.sh test
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test-result --verbose

ROS_DOMAIN_ID=91 ROS_LOG_DIR="$PWD/run/ros_logs" python3 -m pytest -q \
  src/strawberry_greenhouse_sim/test/test_unity_control.py \
  src/strawberry_greenhouse_sim/test/test_transient_flower_tf.py \
  src/strawberry_greenhouse_sim/test/test_motion_interlock_ros.py

./sim.sh test-live
```

`test-live` creates its own headless world on ROS domain **93**, Gazebo port **11365**, without the Unity bridge's shared UDP ports. It selects the upper flower by observed geometry rather than assuming a tracking ID. It tests mid-trajectory stop/Servo restoration, restarts the locked attempt, completes alignment and approach, and turns the camera away during the final leg. It measures locked-pose stability, alignment tip drift, final lateral error, sampled approach speed and final position error. It stops its own launch afterward.

The installed upstream MoveIt `move_group` can still exit with signal 11 during shutdown, after assertions complete. This is separate from the running-path tests. The Python TF listeners now use the node's single executor; competing TF spin threads were removed after the ROS regressions exposed shutdown-thread errors.

## Limits

This is geometric simulated arrival, not sensed flower contact, force regulation or biological pollination. The simulated finger-front midpoint is not a calibrated physical pollination tool. Single-view flower normals can be biased or flipped, and the locked estimate retains any initial error. The static-target assumption is specific to this greenhouse. Real moving flowers require independent occlusion handling and renewed pose/uncertainty checks before contact.

A collision-aware path can still be infeasible. The original farther base placement failed the tip-held rotation even after free-roll alternatives; the closer default placement completed it. No collision/joint checks are disabled to force an infeasible path.

## Validation results

The former 0.016 mm arrival result used the internal grasp reference and did not validate the physical finger fronts or Unity plant alignment. It must not be read as fingertip contact accuracy. Current results for the corrected contact point are recorded in `run/staged-motion-result.json` and Unity checks in `run/unity-contact-tip-checks.log`.

The Unity check compares the actual imported flower vertices against the original Gazebo DAE across all 16 plant placements, covering both blossoms. The required local 90° Y correction reconciles COLLADA import `(-x,z,-y)` with the renderer's ROS mapping `(-y,z,x)`. It leaves plant world poses and perception positions unchanged. The original CSV overlay remains approximate and is separate from live perception.

The motion fixture independently computes the finger-front point from live `gripper_link` TF at z=-0.22875 m, checks its agreement with the reported tip and locked target, checks the physical pointing axis, and compares the final point to the nearest mesh-derived flower center. Arrival at the frozen estimate and error against the independent mesh reference are reported separately.

Corrected-tool validation (2026-11-02): Unity standalone build and play-mode checks passed. The imported flower vertices matched the original Gazebo geometry across all 16 plants with maximum error **0.000492 mm**. The full isolated motion fixture passed at the original base placement `(0.10, 0.75, 90°)` with startup torso lift **0.25 m**. Mid-trajectory cancellation and Servo restoration passed; the locked target stayed fixed while the camera was turned away for the final approach.

| Check | Measured |
| --- | --- |
| Reported contact-tip error against locked perception target | 0.026 mm |
| Independently computed physical finger-front error against locked target | 0.027 mm |
| Physical finger-front error against nearest mesh-derived flower center | 3.07 mm |
| Reported tip versus independently computed finger front | 0.0021 mm |
| Physical finger axis versus inward estimated normal | 0.0013° |
| Maximum contact-tip deviation from stand-off during alignment | 1.10 mm |
| Maximum lateral deviation during inward motion | 0.048 mm |
| Maximum sampled inward speed | 4.20 mm/s |
| Target observation age at completion | 42.59 s |

These are simulation geometry checks. Mesh comparison provides an independent reference for this target; the submillimeter controller error is relative to the frozen perception estimate and does not imply submillimeter perception accuracy for every flower.
