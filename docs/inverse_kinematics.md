# Damped differential inverse kinematics

## Scope and conventions

The NumPy solver consumes the existing URDF-derived `RobotKinematics`, `arm_jacobian` and `whole_body_jacobian`. No assets, collision policy or existing controller are modified. Targets are always in the world frame, even for arm-only IK. The base height is fixed; roll and pitch are zero. The TCP defaults to `ur_arm_ee_link` (not a calibrated grasp point).

| Mode | Task rows | Velocity coordinates |
|---|---:|---:|
| Arm position | 3 | 6 arm joints |
| Arm pose | 6 | 6 arm joints |
| Whole-body position | 3 | 3 body-frame base velocities + 6 joints |
| Whole-body pose | 6 | 3 body-frame base velocities + 6 joints |

The world-frame geometric twist is `[linear; angular]`. For a full target pose, `e = [p_goal-p; Log(R_goal R.T)^vee]`; the orientation error is the principal SO(3) logarithm, not subtraction of Euler angles. At exactly pi the rotation axis sign is ambiguous; either gives an equivalent rotation. For arm-only IK the base-frame arm Jacobian is rotated into the world frame. Position-only mode uses only the first three rows; orientation is not controlled or measured by the position-only convergence criterion.

## DLS and configuration updates

`damped_least_squares(J, v, damping)` solves

```
min_u ||J u - v||² + lambda² ||u||²
u = J.T solve(J J.T + lambda² I, v)
```

For pose tasks, scale the angular rows and angular errors by a characteristic length `orientation_length=0.3 m`. With `S=diag(1,1,1,L,L,L)`, solve using `S J` and `gain S e`. This is task-unit scaling, not a base/arm preference or adaptive weighting. The default damping is 0.05 in the scaled coordinates. The numerical input norm mixes translational and angular rates; explicit coordinate normalization and base/arm preference weights belong to the next milestone.

The nominal integration step is 0.05 s, gain 4, arm speed cap 1 rad/s per joint, planar base speed cap 0.5 m/s, yaw speed cap 1 rad/s. A common scaling factor reduces the DLS velocity if a cap is exceeded. Integrate the base using the SE(2) exponential for a constant body twist, not world-frame addition. The arm update is projected into its URDF joint interval (optionally intersected with MJCF limits). A backtracking step is accepted only if the scaled Cartesian error decreases. This elementary guard is not a constrained least-squares/QP solution and may stall at a bound. `differential_step()` alone applies speed caps, not position guards.

`solve()` returns final arm and base configurations, status (`converged`, `stalled`, `max_iterations`), accepted iterations, error norms, and configuration history including the start. It converges at position error <= 1 mm and, for pose tasks, rotation error <= 0.5 degrees. The history is a kinematic iteration trace, not a dynamically feasible time-parameterized trajectory; backtracking can shorten individual integration intervals. No collision checking or recovery is performed. Never execute the trace on hardware as-is.

## Run from repository root

```bash
python -m unittest discover -s tests -p test_inverse_kinematics.py -v
URDF=assets/ridgeback_ur5_perception_v2/portable/ridgeback_ur5.urdf
DRIVE=assets/ridgeback_ur5_actuated_v2/portable
EVAL=outputs/evaluations/whole_body
python -m scripts.whole_body.validate_inverse_kinematics \
    --urdf "$URDF" --samples 100 --output "$EVAL/ik_urdf.json"
python -m scripts.whole_body.validate_inverse_kinematics \
    --urdf "$URDF" --model "$DRIVE/ridgeback_ur5_physics.xml" \
    --samples 100 --output "$EVAL/ik_physics_limits.json"
python -m scripts.whole_body.validate_inverse_kinematics \
    --urdf "$URDF" --model "$DRIVE/ridgeback_ur5.xml" \
    --samples 100 --output "$EVAL/ik_visual_limits.json"
```

The benchmark produces four local reachable targets per seeded sample: each arm target is generated from a perturbation of the initial arm configuration, and each mobile target additionally perturbs the base pose. It also checks a bounded finite command at the zero arm posture (prints singular values), one arm-unreachable position based on a conservative chain-length bound and the same target with the base enabled. It requires >=95% expected outcomes per group and zero nonfinite states, joint bound violations and fixed-base motion. The benchmark does not test arbitrary large orientation errors, global completeness or collision-free reachability. `--model` checks compiled joint limits only; native FK is tested separately below.

## MuJoCo kinematic demonstration

```bash
python -m scripts.whole_body.demo_inverse_kinematics \
    --urdf "$URDF" --model "$DRIVE/ridgeback_ur5.xml" \
    --mode whole-body --task position --offset .3 .1 0 --headless
python -m scripts.whole_body.demo_inverse_kinematics \
    --urdf "$URDF" --model "$DRIVE/ridgeback_ur5.xml" \
    --mode whole-body --task pose --offset .3 .1 0
```

Try `--mode arm` and smaller offsets, e.g. `.03 .02 0`. The demo uses the runtime initial configuration and fixed gripper, writes the kinematic iterates to `qpos`, and calls `mj_forward`, not `mj_step`. The green sphere marks the target position. The headless run compares every iterate to native wrist FK composed with the existing rigid TCP offset. It exits nonzero on nonconvergence or native mismatch above 1e-5 m / rad. Run with both MJCF variants for regression. This is deliberately not closed-loop actuator control or interactive marker teleoperation. Arbitrary offsets can fail or cause collisions, even when IK converges.

## Initial development checks

Nine NumPy unit tests passed in a temporary harness containing a reconstruction of the existing kinematic interfaces and synthetic fixture. A separate 100-sample benchmark using the base-to-TCP chain and joint limits retrieved from the V2 portable URDF (reconstructed as a minimal URDF) passed 100/100 cases in each of the four local modes, plus the mobile reach and fixed-base unreachable tests. The largest position error among successful cases was 0.9995 mm and largest controlled orientation error was 0.4754 degrees. Native MuJoCo execution and full repository integration remain to be validated locally; the temporary harness is not part of this patch.

Next: weighted whole-body DLS with explicit base/arm scaling, followed by constrained differential IK/QP using the validated distance Jacobian. No collision-aware safety claim is made here.
