# Mecanum drive — flat-floor prototype

This derivative preserves the validated perception MJCF and its seven arm/gripper motors. It adds four torque motors, using a conventional X-pattern 45° roller constraint. The wheels retain their original cylinder geometry; explicit normal-only wheel/floor pairs replace ordinary tangential friction for those pairs only. `MecanumController` supplies directional traction at the wheel-floor contact points each physics step. **Run through the provided runtime, not the unmodified native viewer or simulation scripts:** without custom traction the wheel/floor pairs are frictionless.

Geometry: radius 0.0759 m, longitudinal half spacing 0.319 m, lateral half spacing 0.2755 m; FL, FR, RL, RR. All joint axes are +Y. Inverse rows are `[1,-1,-a]`, `[1,1,a]`, `[1,1,-a]`, `[1,-1,a]` divided by radius, with `a=L+W`. The forward matrix is the pseudoinverse. Encoder odometry integrates measured unwrapped wheel position differences using the SE(2) exponential map, with no ground-truth corrections after initialization.

At a floor contact, `J` is the wheel-body point Jacobian and `t` is the unit direction `[1,s,0]/sqrt(2)` rotated by chassis yaw, where `s = [-1,+1,+1,-1]`. The scalar slip is `t^T J qvel`. The contact force is `-c * slip`, clipped by `mu * N` using an estimated normal load from a forward solve without custom traction. Wheel-level damping is distributed over active contact points in proportion to their normal loads. The generalized force is `J^T t f`; the traction power is nonpositive. Normal load estimates and tangential forces are not jointly solved. This is a phenomenological planar approximation, not a rigid no-slip constraint or explicit roller model. It is not suitable for slopes, terrain transitions, wheel obstacles or hardware transfer without further validation. The runtime owns `qfrc_applied` and must be called at the physics timestep. No base state is overwritten. Initial parameters (wheel velocity P gain 4 N m s/rad, limit 20 N m, speed cap 12 rad/s, damping 600 N s/m per wheel, mu 0.7) are provisional simulator values, not manufacturer specifications.

## Run from repository root

```bash
python -m unittest discover -s tests -p test_mecanum.py -v
BASE=assets/ridgeback_ur5_perception/portable
DRIVE=assets/ridgeback_ur5_actuated/portable
python scripts/add_mecanum_actuators.py --source "$BASE/ridgeback_ur5_physics.xml" --output "$DRIVE/ridgeback_ur5_physics.xml"
python scripts/add_mecanum_actuators.py --source "$BASE/ridgeback_ur5.xml" --output "$DRIVE/ridgeback_ur5.xml"
python scripts/validate_mecanum.py --model "$DRIVE/ridgeback_ur5_physics.xml" --case forward --output outputs/evaluations/mecanum/forward
python scripts/validate_mecanum.py --model "$DRIVE/ridgeback_ur5_physics.xml" --case left --output outputs/evaluations/mecanum/left
python scripts/validate_mecanum.py --model "$DRIVE/ridgeback_ur5_physics.xml" --case yaw_ccw --output outputs/evaluations/mecanum/yaw_ccw
python scripts/validate_mecanum.py --model "$DRIVE/ridgeback_ur5_physics.xml" --case all --output outputs/evaluations/mecanum/physics
python scripts/drive_mecanum_demo.py --model "$DRIVE/ridgeback_ur5.xml" --case left
```

The derivative references baseline mesh files through relative paths; keep both directories together in the repository. No mesh duplication. Geometry and arm/gripper home/control must match the preceding perception baseline. Each validation case resets the robot, settles for 1 s, aligns the initial encoder pose with ground truth, applies a 1 s smooth ramp, 3 s hold, 1 s ramp down and 1 s stop. Tracking RMSE is evaluated in the final 2 s of the hold; odometry error is measured across the complete 6 s command. JSON reports include actual chassis twist, encoder pose, ideal command pose, wheel tracking, slip, normal loads, arm error, mimic residual and contact diagnostics. NPZ traces use 50 Hz sampling. The engineering gates are provisional and not claims of physical accuracy. Investigate failed tests before changing limits. `--case all` includes stationary, +/- X, +/- Y, +/- yaw and combined motion. Keep raw traces local unless needed.

Native execution requires the existing project scripts and MuJoCo. Pure NumPy tests are independent of MuJoCo. The prototype does not implement a ROS node or Gazebo wheel controller, and is not directly portable to Isaac Lab without implementing an equivalent traction or roller model. Existing baseline tests intentionally require seven actuators; do not use them unchanged on the eleven-actuator derivative.
