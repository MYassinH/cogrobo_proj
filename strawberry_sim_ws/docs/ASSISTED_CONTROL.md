# Manual, assisted and autonomous control

Unity's mode button and **M** cycle **Manual → Assisted → Autonomous → Manual**. The confirmed mode comes from the ROS command gate. A switch clears both input sources, publishes a stop, disables autonomous execution and waits for the execution owner to release the arm and restart Servo. A 0.25 s quiet interval prevents stale operator commands from resuming. Enable fresh manual/assisted input with C after switching.

## Operator controls

Start the simulator and Unity in separate terminals from `strawberry_sim_ws`:

```bash
./sim.sh gazebo --headless
./sim.sh unity
```

Restart an older simulator and close the older viewer first; running processes retain their previous code.

| Mode | Input |
| --- | --- |
| Manual | C enables controls; arrows drive the base; I/K, J/L, U/O translate the tool; Shift rotates it. |
| Assisted | Select a flower; press C; hold left mouse outside the HUD and drag for 2D tool movement; hold Z to advance; hold X to retreat. |
| Autonomous | Choose a flower, then click **Start autonomous approach**. Choosing this mode alone does not start motion. |

Space, C, losing focus or releasing the assisted mouse/keys stops manual/assisted movement. Space and the Stop button cancel autonomous execution. Camera controls remain R, right drag and WASD/Q/E. Base keyboard commands are available in Manual mode. Release/repress input after changing the flower. Mouse drag does not select another flower while assisted controls are enabled; disable C first to click a new marker, or use Tab.

Assisted and autonomous guides are visible without T. In Manual mode, T toggles the target/guide display. Blue connects the physical contact tip to the 15 cm stand-off; green shows the flower-normal segment. Magenta is the assisted cursor goal. Unlit overlay materials keep these guides visible through the gripper, leaves and other geometry; they do not move the geometry or the target.

## Assisted motion

The target is the existing immutable perception lock in `gazebo_world`. Cursor motion is restricted to a plane perpendicular to its normal. Entering the mode preserves the current axial distance; Z/X explicitly change that distance. The 15 cm stand-off remains the visual reference. A drag starts relative to the current fingertip, so pressing the mouse does not snap to an unrelated screen point. The cursor-plane basis is anchored when dragging, including for views that see the work plane edge-on.

A proportional velocity controller turns tangent-plane cursor error into movement. It retains full movement toward the normal line and attenuates movement away by `1 / (1 + (lateral_distance / 0.025)^2)`: the away gain is 0.5 at 25 mm and 0.2 at 50 mm. This is software motion resistance; no physical force is sent to a mouse or haptic device.

While left mouse, Z or X is held, a bounded orientation controller aligns the tool's forward axis with the inward flower normal. Wrist translation compensates angular motion through the measured finger-front offset, holding the actual `flower_contact_tip`. Roll around the pointing axis is unconstrained. Z allows coarse inward repositioning while more than 5 cm from the flower. If lateral error is at least 15 mm or pointing error is at least 5 degrees, it slows to a stop at the 5 cm guard. Only an aligned, centred tool can enter the final approach zone. X holds the current orientation while retreating, so automatic alignment does not compete with escape motion.

After Servo reports a joint-limit halt during a held gesture, automatic orientation pauses for that gesture. Mouse translation and coarse Z/X commands remain available under Servo's existing limits. Reposition, release all assisted input, then re-engage to retry alignment. Returning Servo status to zero alone does not resume the blocked rotation; this avoids halt/retry chatter. If a requested direction itself violates a robot limit, Servo still stops it.

Servo slowdown/stop reasons (singularity, collision or joint limits) appear in the assisted status while input is held.

Assisted translation is capped at 0.06 m/s, regardless of a higher Manual slider value. Within 20 mm of the flower, inward speed is at most 0.005 m/s and tapers toward a 1 mm contact-plane margin. Cursor dragging alone commands no axial approach. Assistance does not command motion after input release, when input is older than 0.20 wall seconds, when its target ID/timestamp differs, when robot TF is stale, or when the corrected collision-scene heartbeat is lost. Bridge receipt timestamps prevent queued old ROS input from becoming fresh again.

MoveIt Servo retains its collision, singularity and joint limits. A Cartesian command cannot guarantee reachability from every arm posture. The greenhouse models have no flower contact/force physics; the stop margin is geometric and retains any perception error.

## ROS interfaces

| Interface | Purpose |
| --- | --- |
| `/strawberry/control_mode_request` (`std_msgs/String`) | Request `manual`, `assisted` or `autonomous`. |
| `/strawberry/control_mode` (`std_msgs/String`, JSON) | Confirmed mode, pending transition and autonomous-enabled state. |
| `/strawberry/assisted_input` (`std_msgs/String`, JSON) | Validated local cursor goal, Z/X direction, operator engagement and receipt time. |
| `/strawberry/assisted_state` (`std_msgs/String`, JSON) | Guidance state, alignment, distance, lateral resistance and stop reason. |
| `/strawberry/assisted_twist`, `/strawberry/assisted_clutch` | Dedicated assisted source, exclusively selected by the shared gate. |
| `/strawberry/enable_flower_control` (`SetBool`) | Backward-compatible explicit autonomous start/stop; false restores Manual. |

## Verification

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
./sim.sh test-assisted
```

The full fixture uses ROS domain 93, Gazebo port 11365 and private UDP command/state ports 15098/15099. It first verifies the existing autonomous path and cancellation, then tests assisted retreat, a deliberately introduced manual tilt, normal alignment, tangent-plane movement, centering, slow inward motion, release, loss of the operator heartbeat and return to Manual. Physical motion deadlines use simulation time, with bounded wall-time fallbacks. Finger-front position is independently computed from `gripper_link` at z=-0.22875 m.

Unity's `VisionIntegrationChecks.BuildAndRun` also checks the mode cycle, cursor plane, private UDP mode/start serialization and all plant mesh placements. Run with a graphics device (`-batchmode -force-glcore`, without `-nographics`) to execute the pixel test: the actual normal guide must render behind an opaque cube. Output is `run/assisted-guidance-render.png`.

Reports: `run/assisted-motion-result.json`, `run/staged-motion-result.json`, `run/assisted-ros-checks.log`, `run/assisted-unity-checks.log` and `run/assisted-unit-checks.log`.

## Recorded validation (2026-11-02)

The package checks report **87 passed**, and **12 isolated ROS checks passed**. Unity built the standalone viewer and passed mode-cycle, cursor-plane, real UDP mode/start serialization, duplicate-start prevention, geometry and rendered-guidance checks. The actual normal line produced **72 visible test pixels behind an opaque cube**.

The final full fixture passed the original autonomous sequence, cancellation/occlusion checks and the following assisted checks:

| Check | Measured |
| --- | --- |
| Retreat along normal (X) | 40.2368 mm |
| Initial manual tilt | 1.8780 ° |
| Pointing error after assisted alignment | 0.9991 ° |
| Finger-front drift during alignment | 0.1306 mm |
| Cursor-plane lateral displacement | 20.0728 mm |
| Uncommanded axial displacement during cursor move | 0.2509 mm |
| Final and minimum contact-plane margin during Z input | 1.6997 mm |
| Drift after input release | 0.0000 mm |
| Drift after operator heartbeat timeout | 0.0000 mm |

Distances above use the independent physical finger-front transform and the frozen perception normal. They do not imply equal accuracy against a real flower. Servo can reduce speed according to robot limits; the test requires an actual four-centimetre retreat and uses simulation-time motion deadlines. It does not bypass any Servo collision, singularity or joint limit to obtain a pass.

## Joint-limit recovery regression

A reported stuck posture had arm_2_joint at about 0.918 rad and pointing error about 49 degrees. The installed model's soft upper bound is 1.02083 rad; Servo's unchanged 0.1 rad margin makes its effective cutoff approximately 0.92083 rad. The automatic pointing correction increased that joint and caused Servo to halt the combined Cartesian command.

The regression fixture collision-checks a plan to the measured seven-joint posture in its isolated world. It reproduces the halt, checks that pointing correction remains paused during the same held gesture, verifies at least 20 mm of operator-requested inward repositioning outside the final 5 cm, confirms arm_2 moves away from its upper bound, then checks that releasing/re-engaging retries alignment. It does not require an infeasible local pointing correction to override a robot limit. Some arm postures can still require Manual repositioning or a different global posture, especially if another joint reaches its limit during centering.

The first reproduced recovery moved inward 25.4 mm and reduced arm_2 from 0.917 to 0.816 rad, with the blocked angular command held at zero. Its separate report is `run/assisted-recovery-result.json`. The full `test-assisted` fixture now includes this regression after the ordinary autonomous and assisted checks. Run `python3 scripts/test_assisted_flower_control.py --recovery-only` from a sourced workspace to isolate it.

Final recovery validation: **90 package checks**, **12 isolated ROS checks**, the Unity build/pixel checks, and the combined autonomous + assisted + recovery fixture passed. In the measured-posture regression, axial distance decreased from 144.90 to 119.52 mm while automatic rotation stayed paused, and arm_2 decreased from 0.9169 to 0.8167 rad. Re-engagement retried alignment, reducing pointing error from 47.56° to 43.55°, before a further joint-limit pause. This last pause is explicitly recorded as `alignment_limit_after_retry`; the regression verifies recovery and retry, not guaranteed full normal alignment from an arbitrary constrained posture.
