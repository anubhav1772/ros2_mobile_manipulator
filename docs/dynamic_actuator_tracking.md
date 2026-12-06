# Dynamic actuator tracking

This additive milestone reuses the existing `JointPDController` (gravity compensation enabled) and `MecanumController` (torque control and flat-floor directional traction). `DynamicActuatorRuntime` accepts a body-yaw-frame twist and seven joint position/velocity references (six UR5 joints and the fixed gripper). It uses `MecanumController.step` to apply the two actuator systems and advance `mj_step`; there is no pose assignment during execution. Initialization and separate contact preflight are the only kinematic state edits. The existing traction stability restriction of physics timestep <= 0.0005 s is retained.

The validator tests stationary, base-only, arm-only and simultaneous tracking. Each case settles for one second, executes a six-second analytic reference, and stops on an unexpected native contact or excessive tilt. The base command ramps in over one second, holds until four seconds and ramps out until five seconds. The arm follows a two-second quintic move, one-second hold, two-second return, one-second rest. The gripper stays at home. References are bounded by the existing 0.5 m/s base, 1 rad/s yaw, 1 rad/s arm and 12 rad/s wheel limits. Measured speeds and actuator saturation are logged, not certified bounded by the reference limits.

## Run

```bash
python -m unittest discover -s tests -p test_dynamic_actuator_tracking.py -v
python -m scripts.whole_body.validate_dynamic_actuator_tracking --model "$DRIVE/ridgeback_ur5_physics.xml" --case all --output "$EVAL/dynamic_actuator_physics"
python -m scripts.whole_body.validate_dynamic_actuator_tracking --model "$DRIVE/ridgeback_ur5.xml" --case combined --output "$EVAL/dynamic_actuator_visual" --viewer
```

Outputs: `metrics.json` and per-case NPZ traces (50 Hz plus final state). Tracking gates are provisional engineering criteria: arm peak position error < 0.05 rad, final position error < 0.02 rad, final joint speed < 0.03 rad/s; base plateau RMSE < 0.07 m/s per planar component and < 0.10 rad/s yaw; wheel plateau RMSE < 0.6 rad/s; final base twist components < 0.05 in corresponding units. Other gates cover contacts, tilt, joint range and gripper/mimic tracking. Arm velocity RMSE, actual peak speeds and torque saturation are diagnostics. Use them to tune later Cartesian control and collision robustness. The preflight uses native contact detection only, not the full collision policy. A pass is not a clearance or hardware safety guarantee. Simulation-specific ground-truth feedback is used; no estimator or sensor noise yet.

The runtime is intended for reuse by dynamic Cartesian control. Keep motion references bounded, and measure actual full physical configurations for future clearance queries; do not overwrite actual robot state with planar kinematic poses. The controller does not implement emergency stopping or continuous collision detection. No native simulation was executed in the patch generation environment (MuJoCo unavailable). Five pure NumPy reference tests passed.
