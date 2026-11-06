# Unity / Gazebo synchronization check — 2026-10-22

Tested the main Unity Editor in Play mode against the existing headless Gazebo simulation. No Gazebo graphical client was running. Used a temporary read-only Editor recorder to sample actual rendered robot-link transforms, and compared them to live ROS TF after the documented coordinate conversion. The recorder was removed afterward.

## Results

- 387 complete samples; 13,932 link-transform comparisons. All 36 visual links remained active; the bridge frame list contains those links plus `base_footprint` (37 total).
- Concurrent Unity-to-TF position difference: median <0.001 mm, 95th percentile 0.711 mm, maximum 1.423 mm. Samples were asynchronous, so these differences include normal stream delay during movement.
- Orientation difference: 95th percentile 0.019 degrees, maximum 0.827 degrees across all links, including rotating wheels.
- Unity's time since its latest applied packet: median 38 ms, maximum 94 ms during motion. This is reception freshness, not a measurement of full physics-to-display latency.
- Sent base commands through `/key_vel`: 2 s reverse at 0.04 m/s, stop, 2 s forward at 0.04 m/s, stop. Measured ROS base displacement during each command phase was approximately 14 mm and 13 mm; Unity followed both directions. Command duration is wall time; the simulation ran slower than real time.
- Sent arm commands through the existing clutch/gate/Servo path: 2 s upward at 0.01 m/s, stop, 2 s downward at 0.01 m/s, stop. Tool displacement during the phases was approximately 4 mm upward and 5 mm downward; Unity followed. Servo status remained 0 (no warning). Zero twists and a released clutch were sent afterward.
- Paused only the pose bridge for 1.3 s. Unity cleared `haveTool` when data became stale, then restored live tool data automatically after the bridge resumed. Physics continued independently.

## Absolute-position limitation

The bridge reads `world`-frame TF, with a static `world → odom` alignment and controller odometry for the moving base. It does not query Gazebo's ground-truth link poses. Independent `/get_entity_state` checks found a base-position difference of 1.44 mm before and 4.84 mm after the drive test. This includes ground-height/physics differences and accumulated odometry error. Unity closely mirrors TF, but should not be described as an exact ground-truth pose mirror. Longer driving could increase the offset; this test does not establish long-run accuracy or flower-contact accuracy. A future exact-ground-truth mode should align the robot root from Gazebo state rather than relying only on odometry.

## Operation

The path is ROS commands → Gazebo controllers/physics → TF → live pose bridge → Unity. Unity currently has no robot-command sender. Its WASD/Q/E keys move only the camera.

For headless simulation plus Unity, run these in separate terminals from the workspace root:

```bash
./sim.sh launch gzclient:=False
./sim.sh vr-bridge
./sim.sh drive
```

Open Unity's `Assets/Scenes/GreenhousePreview.unity` and press Play. Focus the drive terminal for base arrows/WASD; Space stops and Q exits. Do not start a second simulation or bridge if one is already running.

For the Gazebo graphical controls, launch with `./sim.sh launch` instead. Focus Gazebo for base arrows/WASD and arm Ctrl+I/K, J/L, U/O (translation); add Shift for rotation. Release to stop. Unity follows automatically. With that graphical launch, closing Gazebo also shuts down the simulation. Closing Unity leaves Gazebo running.

Raw measurements and summary are in `run/unity-sync-motion.json`, `run/unity-sync-summary.json`, and `run/unity-sync-recovery.json`. Test helpers are `run/test_unity_sync.py` and `run/analyze_unity_sync.py`. The motion helper requires the temporary Editor recorder and intentionally refuses to drive without its live data; it is retained as a record of the test, not an everyday control tool.
