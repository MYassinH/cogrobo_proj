# Manual, assisted and autonomous control

Unity's mode button and **M** cycle **Manual → Assisted → Autonomous → Manual**. Switching clears input, stops autonomous execution and waits for Servo ownership to return. Enable fresh operator control with **C**. Selecting Autonomous alone never starts motion.

## Operator controls

From `strawberry_sim_ws`, in separate terminals:

```bash
./sim.sh gazebo --headless
./sim.sh unity
```

Rebuild with `./sim.sh build` and restart the simulator after controller changes. Close the older Unity player before reopening it; the launcher rebuilds the player when its source changes.

| Control | Assisted behavior |
| --- | --- |
| C | Enable/disable robot controls |
| Left mouse held outside the HUD + drag | Move sideways in a plane through the fingertip, perpendicular to the flower normal |
| Z | Move inward toward the flower plane along its normal, at every lateral offset and orientation |
| X | Retreat outward along the normal, at every lateral offset and orientation |
| B | Toggle alignment of the tool's forward axis with the inward normal; stays active without mouse/Z/X |
| Space | Stop and disable controls, including the B latch |
| Tab | Request the next flower; selection clears the B latch |

Release mouse/Z/X to stop their translation. B alignment remains active until B is pressed again, controls are stopped, the target changes, or focus/connection is lost. Returning to the viewer requires C, then B if alignment is wanted. B is initially off. Mouse drag cannot select another flower while controls are enabled; disable C before clicking a new marker, or use Tab.

Manual retains arrows for the base and I/K, J/L, U/O for tool translation (Shift for rotation). Camera controls remain R, right-drag and WASD/Q/E. Autonomous retains its explicit Start button.

## Shared-control geometry and resistance

The selected flower centre and outward normal remain locked in `gazebo_world`. The control point is the measured `flower_contact_tip` at the gripper finger fronts. For tip p, centre c and unit outward normal n, the signed axial distance is `s = dot(p-c,n)`. The closest point on the normal line is `q = c+s*n`; lateral offset is `r = p-q`.

**There is no centring or orientation gate on Z/X and no automatic translation or stage handover.** Z/X always mean inward/outward. B correction continues during retreat; switch B off when retreat without rotation is preferred. Joint/collision/singularity limits still apply.

Mouse error is projected onto the sideways plane. A Cartesian PID produces a bounded velocity using P=4/s, I=0 and derivative damping D=0.1 on measured tip velocity. Integral starts disabled to avoid windup; the implementation supports conditional integration, a bounded integral and reset during resistance saturation. Mouse release clears the PID, including when B remains on. Tip velocity is estimated using simulation TF timestamps with 0.1 s smoothing.

Only the outward radial component of mouse velocity is attenuated by:

```text
g_line = 1 / (1 + (max(0, lateral_distance - 0.025) / 0.010)^2)
```

Inside 25 mm there is no lateral resistance. Moving toward the line or around it retains the corresponding command component. The outward gain is 0.8 at 30 mm, 0.5 at 35 mm, and about 0.308 at 40 mm. This same resistance applies at every axial distance, including near and at the flower plane. Assistance never attracts the tip to a fixed point.

Inward resistance starts 50 mm before the contact margin. With `h = max(0, s-contact_margin)` and `t = clamp(h/0.05, 0, 1)`, the inward gain is `t*t*(3-2*t)`. Gain is 1 at 50 mm clearance, 0.5 at 25 mm, 0.104 at 10 mm and zero at the boundary. X is not attenuated by this gain. The overall tip translation limit is 0.06 m/s; inward speed within 20 mm of the margin is also capped at 0.005 m/s.

The default contact margin is **2 mm**. A separate one-sided barrier bounds commanded inward velocity by twice the remaining available clearance per second, with a sampled-step bound. Available clearance subtracts a stopping reserve based on measured inward velocity, 0.20 s command latency plus TF age, and an assumed 0.10 m/s² deceleration. These are conservative initial controller assumptions, not a measured guarantee for every robot posture. Existing Servo smoothing, tracking and perception errors require independent physical-tip validation. The guard protects commanded motion relative to the estimated flower plane; plants have no contact/force physics.

B uses **continuous task-priority joint control**. Its primary task contains fingertip XYZ velocity and two pointing rates; roll about the tool's forward axis is free. The seven arm joints therefore have two local null-space directions. A small constrained optimiser uses those directions to improve joint clearance, task singularity conditioning and directional movement effort toward the normal line (outside the tolerance) or flower centre (inside it). This changes posture without adding centring or automatic approach. B-only input holds the fingertip at its engagement position and corrects small integration/smoothing drift.

The primary task is preserved in the velocity model. Task-scale optimisation searches the entire feasible interval, including intervals that exclude zero under acceleration limits; it does not assume that stopping is an admissible intermediate scale. It is uniformly slowed when joint bounds or the five-dimensional task singularity require it. The optimiser retains the existing 0.1 rad soft-limit margin, bounds joint speed at 0.35 rad/s and total tool angular speed at 0.20 rad/s, and regularises velocity changes. Large initial alignment errors are acquired more gently near a joint limit so that alignment does not consume all operator movement freedom. Small pointing corrections retain full gain to hold an already aligned tool.

Three short predicted joint states must pass MoveIt collision queries. An approval expires after 0.15 wall seconds and is invalidated by target, input-gesture or excessive joint-state changes. Ordinary cursor-speed updates do not cancel an in-flight collision query or erase a still-valid approval. Each output cycle scales an approved joint-space ray against the latest requested speed, direction, outward radial limit, inward margin, pointing correction and joint clearance. It can slow a checked ray, but requires a fresh collision approval to change direction. A direction reversal stops the old ray immediately. Unapproved motion still produces zero joint commands. The original 0.20 s operator deadline is unchanged. The preview also rejects motion across the flower-plane margin, including nonlinear fingertip displacement during posture changes. This remains a local model and is not a global path/reachability guarantee.

The gate selects the complete assisted command atomically, carrying the original operator receipt deadline. It sends either a Twist or a JointJog to Servo and clears the other input every cycle. Switching routes includes two zero-output cycles; stopping, timeout, mode changes and autonomous ownership stop both. Old diagnostic Twist messages cannot override a stale atomic command. Servo retains collision scaling, smoothing, joint position and velocity enforcement for JointJog. Because Servo's Cartesian singularity scaling is not applied to JointJog, the optimiser separately checks the actual five-dimensional task, with slowdown/halt thresholds 17/30 for motion toward a task singularity. No previous joint-limit latch permanently disables posture optimisation; it continuously recomputes feasible motion.

The ROS controller exposes positive metre-valued parameters `line_tolerance` (0.025), `resistance_scale` (0.010), `resistance_distance` (0.05) and `contact_margin` (0.002).

## Visual guidance and freshness

In Assisted, cyan marks the continuously updated closest point on the normal line. The fingertip-to-normal connector is **blue at or within 25 mm**, and **red outside 25 mm**. It immediately returns to red on leaving the tolerance. The colour measures lateral distance only, independently of B, pointing error and axial distance. Green connects the projection to the flower centre. Both connector endpoints use the same displayed fingertip sample, keeping the connector perpendicular in 3D while moving. Assisted display/input uses the controller’s 20 Hz fingertip feedback; autonomous motion status remains a fallback rather than limiting cursor feedback to its slower publication rate. The projection is not filtered independently: doing that previously introduced axial lag and a tilted connector. The controller publishes its configured tolerance even when operator controls are idle, so the colour boundary follows the ROS parameter. There is no automatic centring, snapping or approach handover. Magenta shows the held mouse goal. Assisted/Autonomous guides are visible without T; Manual retains the T toggle. Autonomous still displays its fixed stand-off and staged connector.

The HUD reports B state, pointing error, lateral/inward gains and Servo stop reasons. This is software motion resistance: a normal mouse receives no physical force feedback.

Input older than 0.20 wall seconds, target-ID/timestamp mismatch, stale robot TF, loss of corrected collision-scene heartbeat, or autonomous ownership stops assisted output. The B state travels in every fresh operator packet; it cannot survive a lost operator stream as an independent motion source.

## Interfaces

| Interface | Content |
| --- | --- |
| `/strawberry/control_mode_request` | Request manual, assisted or autonomous |
| `/strawberry/assisted_input` | Validated cursor, advance, `mouseActive`, `alignNormal`, target identity and original receipt timestamp |
| `/strawberry/assisted_state` | Tip/projection, lateral and angular error, resistance gains, stopping reserve, B state and stop reason |
| `/strawberry/assisted_command` | Atomic Twist/JointJog/stop selection with original input deadline |
| `/strawberry/servo_joint_jog` | Gated continuous joint commands while B is enabled |
| `/strawberry/servo_twist` | Gated Cartesian commands for Manual and B-off Assisted |
| `/strawberry/assisted_twist`, `/strawberry/assisted_clutch` | Requested Cartesian diagnostics and legacy source compatibility |

Older packets without `alignNormal` default to alignment off. Both new flags must be JSON booleans. Disabled/expired input resets tracking, fingertip hold and pending/approved joint motion.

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

The full fixture uses ROS domain 93, Gazebo port 11365 and UDP ports 15098/15099. It checks the existing autonomous sequence and cancellation, then assisted retreat, B-only alignment, tangent-plane motion, near-plane stopping, release, timeout and joint-limit recovery. It measures the physical finger front independently from `gripper_link`, rather than trusting controller feedback.

`VisionIntegrationChecks.BuildAndRun` builds the Unity player and checks B serialization without held translation, toggle/reset behavior, cursor geometry, moving perpendicular projection and red/blue tolerance feedback, mode/start packets, plant placement and guide rendering. Run with a graphics device (`-batchmode -force-glcore`, without `-nographics`) for the occlusion pixel test.

The controller tests exercise simultaneous resistance near the flower, ungated unaligned approach, tolerance, no unrequested translation, PID release/anti-windup, stopping reserve, 400 random normal orientations and a 10,000-step boundary hold. These analytical checks establish properties of the commanded velocity model, not a universal physical tracking guarantee.

## Earlier validation on 2026-11-09 (before the 15 mm update)

The build, **116 package checks** (including 38 focused controller checks), **13 isolated ROS checks**, Unity standalone build/integration/guide rendering and the complete isolated autonomous + assisted + joint-limit recovery fixture passed. The final receipt-expiry regression also verifies that delayed B packets retain the original bridge deadline.

| Physical assisted measurement | Result |
| --- | --- |
| Normal retreat | 40.13 mm |
| B-only pointing error after alignment | 0.994° |
| Fingertip drift during alignment | 0.250 mm |
| Sideways displacement | 20.16 mm |
| Axial drift during that sideways move | 0.347 mm |
| Near-flower sideways gain | 0.744, while inward gain remained below 0.02 |
| Minimum clearance during maximum-speed approach/hold | 2.391 mm |
| Drift after input release | 0.0131 mm |
| Drift after heartbeat timeout | below 0.001 mm |

Recovery reproduced the shoulder limit, allowed inward translation while the blocked rotation stayed latched, and retried alignment after switching it off/on. The retry encountered another joint limit: successful recovery does not imply full alignment is reachable from that posture.

Reports: `run/assisted-resistance-validation.json`, `run/assisted-resistance-live.log`, `run/assisted-resistance-unit.log`, `run/assisted-resistance-package-final.log`, `run/assisted-resistance-ros.log` and `run/assisted-resistance-unity.log`.

## Earlier 15 mm connector and roll-only validation (2026-11-09)

The ROS build, **132 package checks** (including 53 focused control/posture checks), **13 isolated ROS checks**, Unity player build and geometry/render/input integration checks passed. The Unity checks verify the exact 15 mm colour boundary, leaving/re-entering it, actual red/blue materials and perpendicularity over 100 moving tip positions.

The isolated live approach checks passed: B-only alignment reached 0.990°, alignment moved the fingertip 0.167 mm, sideways movement reached 20.06 mm with 0.297 mm axial drift, and maximum-speed approach/hold retained a minimum 2.404 mm plane clearance. Near-flower sideways gain was 0.736 while the inward gain remained below 0.02. Release drift was 0.0041 mm and timeout drift 0.0013 mm.

The separately rerun shoulder-posture regression passed using `collision_checked_roll`, rather than requiring the former joint-limit halt. Minimum joint clearance increased from 0.00394 to 0.01408 rad during initial roll preparation, with about 0.8 mm fingertip displacement. It then allowed more than 25 mm of operator-requested inward movement while pointing error decreased from 45.45° to 41.16°. Re-engagement reduced pointing error further to 37.64° without another joint-limit latch in that check. This verifies improved local recovery; it does not establish complete alignment from the constrained posture.

Reports: `run/assisted-15mm-validation.json`, `run/assisted-15mm-live.log`, `run/assisted-15mm-recovery.log`, `run/assisted-15mm-unit.log`, `run/assisted-15mm-package-final.log`, `run/assisted-15mm-ros.log` and `run/assisted-15mm-unity.log`.

## Earlier continuous whole-arm validation (2026-11-09)

The final build, **152 package checks** (including 73 focused control, protocol, kinematics and optimiser checks), **14 isolated ROS checks**, and the complete fresh autonomous + assisted + recovery fixture passed. The ROS checks exercise real Twist/JointJog source handovers, command expiry, mode changes and autonomous ownership. The numerical checks verify the two-dimensional null space, primary-task equality, joint bounds, continuous cost reduction while holding the tip/axis, the flower-plane preview guard, collision-approval freshness, and separate large-error acquisition versus small-error normal holding.

During a three-second B-only hold, maximum arm-joint movement was **0.02092 rad (1.20°)** while independent physical fingertip drift was **0.0826 mm** and final pointing error **0.0650°**. B-only initial alignment reached 0.970° before the continuous hold, with 0.103 mm fingertip drift. Mouse movement reached 20.56 mm with 0.242 mm axial drift. Maximum-speed approach/hold retained **2.588 mm** minimum plane clearance. Input release and heartbeat timeout both stopped motion, with measured subsequent drift below 0.001 mm. The 15 mm red/blue feedback and both resistance effects remain in place.

The shoulder-limit regression used `continuous_nullspace`: minimum joint clearance increased from 0.00269 to 0.01294 rad during posture preparation, then to 0.04281 rad while allowing **25.40 mm** of inward operator movement. Pointing error decreased from 43.79° to 39.91° during that movement, then to 34.63° on re-engagement without a joint-limit latch. Full alignment at that constrained distant position is still not established; the optimiser improves local freedom while respecting reachability.

Reports: `run/continuous-posture-validation.json`, `run/continuous-posture-live-final.log`, `run/continuous-posture-unit-final.log`, `run/continuous-posture-package-final.log` and `run/continuous-posture-ros.log`.

## Cursor continuity and response validation (2026-11-09)

A read-only recording of operator cursor movement found zero commands in 113/452 B-on samples (25%) even though Servo reported no warning. The task-scale search incorrectly assumed scale zero was feasible under acceleration bounds; a deterministic replay found a feasible 0.23–0.68 interval that the previous solver rejected. Ordinary cursor updates also discarded valid collision approvals. Both cases now have regression tests. The task-scale LP searches the whole interval, and cached approved rays are slowed/rechecked against the latest cursor command while fresh collision queries run at control rate. A 0.1 mm/s numerical tolerance is allowed in the radial velocity comparison. Target/gesture changes, reversal, expiry, model mismatch and control stop remain separate stop conditions.

The cursor proportional gain is now 4/s, with the same 0.06 m/s maximum assisted tip speed. The lateral resistance scale is 10 mm beyond the unchanged 15 mm tolerance: outward gains are 0.8 at 20 mm, 0.5 at 25 mm and 0.308 at 30 mm. Moving toward the normal line retains its requested component. The viewer uses fresh assisted fingertip feedback every control cycle rather than waiting for the slower autonomous status.

The build, **163 package checks** (including 84 focused checks), **14 isolated ROS checks**, Unity player build/render/control checks and the complete fresh autonomous + assisted + recovery fixture passed. Unity tests specifically update assisted tip feedback between unchanged autonomous status packets.

Constant-speed and exponentially changing cursor replays had **zero stop frames after startup**. The live test moves a cursor goal continuously at 10 mm/s with a 10 mm lead, then measures emitted joint commands after the initial settling window: **0% zero-command samples**, longest zero gap **0 s**. The physical fingertip moved across the plane with normal pointing retained. Continuous-posture hold drift was 0.0598 mm; minimum plane clearance during maximum-speed approach/hold was **2.480 mm**. The near-flower sideways gain was 0.310 while inward slowdown remained active. Release, heartbeat timeout and the shoulder-limit recovery check passed. These results cover the measured fixture, rather than guaranteeing identical tracking in every constrained posture.

Reports: `run/smooth-cursor-validation.json`, `run/smooth-cursor-live.log`, `run/smooth-cursor-unit-final.log`, `run/smooth-cursor-package.log`, `run/smooth-cursor-ros.log` and `run/smooth-cursor-unity.log`.
