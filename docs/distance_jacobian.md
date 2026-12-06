# Distance Jacobian (planar whole-body control)

For positive, uncapped closest-point separation, with world-frame witnesses
`p_a`, `p_b`, define `n = (p_b - p_a) / ||p_b - p_a||`. The local distance
rate is `d_dot = n.T @ (J_b - J_a) @ u`, where the point Jacobians are
expressed in world coordinates. MuJoCo `mj_jac` computes native point
Jacobians, projected into the same nine-dimensional control basis as
`whole_body_jacobian`: `[vx_body, vy_body, wz, qdot_1, ..., qdot_6]`.
The returned gradient is a NumPy vector of shape `(9,)` (a row covector).
The root is upright; base height, wheels, rocker and gripper coordinates
are fixed. The first two entries use body-frame translation, not world-frame
translation. This is a MuJoCo-backed derivative, not a backend-independent
geometry solver. It never changes contact filters or advances dynamics.

A positive witness supplies a candidate local derivative, not a certificate
of differentiability. Capped, touching and penetrating results return no
gradient, never a fabricated zero. Pair ordering is immaterial. The world
body is stationary. Self-collision pairs on this single-root robot must have
zero base gradient; this check assumes all non-world bodies belong to the
robot. Do not reuse that check for independent moving obstacles.

## Run from the repository root

```bash
python -m unittest discover -s tests -p test_distance_jacobian.py -v
URDF=assets/ridgeback_ur5_perception_v2/portable/ridgeback_ur5.urdf
DRIVE=assets/ridgeback_ur5_actuated_v2/portable
python -m scripts.whole_body.validate_distance_jacobian \
    --urdf "$URDF" \
    --physics "$DRIVE/ridgeback_ur5_physics.xml" \
    --visual "$DRIVE/ridgeback_ur5.xml" \
    --policy configs/collision_policy.final.yaml \
    --samples 100 --output outputs/evaluations/whole_body/distance_jacobian.json
```

Use your existing MuJoCo environment with native CCD. The native synthetic
test must execute rather than skip. The validator audits assets and requires
a resolved collision policy; correct stale or unresolved policy entries
before running. It checks the home arm configuration and seeded random arm
configurations and yaw angles in both model variants; it does not claim
that random configurations are collision free. Gripper remains at runtime
initialization. The validator uses independent scratch data and
`mj_integratePos` for symmetric perturbations, holding the tangent basis
fixed at the nominal pose. Each perturbation is refreshed with `mj_forward`.

## Report interpretation

- `passed`: stable two-scale finite differences agree within `--atol`.
- `failed`: stable finite differences disagree with the witness derivative.
- `failed_invariance`: robot self-pair has nonzero base gradient (> 1e-6).
- `unstable_fd`: one-sided or two-scale derivatives disagree; possible
  feature switching, numerical noise or nonsmoothness. Not a passing test.
- `invalid_stencil`: a perturbation is capped or lacks valid witnesses.
- `capped` / `nonpositive_or_no_witness`: no nominal gradient available.

The default steps are 1e-5 and 1e-6, absolute gradient tolerance 1e-4,
and finite-difference stability threshold 5e-4. These are initial numerical
criteria, not experimentally calibrated thresholds. The linear base
columns have units m/m, angular columns m/rad. A run passes the limited
smooth-gradient check only when both models have at least `--min-passed`
passing pair/pose instances and no stable mismatch or invariance failure.
Inspect the counts and individual records: the minimum count is not a
coverage guarantee across all pairs, and skipped/unstable cases remain
unvalidated. For a sensitivity study repeat with `--eps 1e-4` and `1e-6`.
Do not treat this report as collision safety validation or as proof of
cross-model gradient equivalence. Before QP integration, investigate
unstable cases near active margins, check relevant pair coverage and
establish a conservative policy for unavailable gradients.

## Scope

This phase checks kinematic derivatives, not continuous swept-volume
clearance, dynamic tracking, penetration recovery, or the collision policy
itself. The numerical validator does not add obstacles to the audited V2
models; the native synthetic test provides a fixed external obstacle case.
