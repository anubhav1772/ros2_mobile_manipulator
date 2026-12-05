# Whole-body kinematics (phase 1)

The NumPy core reads the expanded portable URDF, not hard-coded DH parameters or simulator state. The nominal TCP is the existing `ur_arm_ee_link`, 0.16 m along `ur_arm_tool0` local +Z. It is a rigid control frame, not a calibrated contact/grasp point. `ur_arm_tool0` is also supported as a target. No robot assets are modified.

## Conventions

- Base frame `base_link`: +X forward, +Y left, +Z up.
- State: arm joint positions in URDF order (shoulder pan, shoulder lift, elbow, wrist 1–3); planar base `[x, y, yaw]`, with separately supplied fixed base height `base_z`. Zero roll and pitch. The floating-base dynamics still retain all six root DOFs; the controller abstraction does not.
- FK: `T_BE = robot.forward(q)`; `T_WE = robot.forward(q, base_pose, base_z)`. `base_z` defaults to zero; use measured base origin height when world coordinates are required.
- Twist convention: `[vx, vy, vz, wx, wy, wz]`, expressed in the reference frame, at the TCP origin (not the spatial screw's origin).
- Arm Jacobian: 6×6, base frame. Whole-body Jacobian: 6×9, world frame, input `[vx_body, vy_body, wz, qdot_1, ..., qdot_6]`. The base input is a body twist, not `[xdot_world, ydot_world, yawdot]`.

For a revolute joint, the URDF origin transform is applied before its local-axis rotation. If `p_i` and `a_i` are the joint origin and unit axis in base coordinates, the Jacobian column is `[a_i × (p_E − p_i); a_i]`. Rotate both blocks into world coordinates. The first two base columns are `[R_WB e_x; 0]` and `[R_WB e_y; 0]`; the yaw column is `[e_z × (p_E − p_B); e_z]`.

## Validation

From the repository root:

```bash
python -m unittest discover -s tests -p test_whole_body.py -v

URDF=assets/ridgeback_ur5_perception/portable/ridgeback_ur5.urdf
DRIVE=assets/ridgeback_ur5_actuated/portable
EVAL=outputs/evaluations/whole_body

python -m scripts.whole_body.validate --urdf "$URDF" \
    --model "$DRIVE/ridgeback_ur5_physics.xml" --samples 100 \
    --output "$EVAL/kinematics_physics.json"
python -m scripts.whole_body.validate --urdf "$URDF" \
    --model "$DRIVE/ridgeback_ur5.xml" --samples 100 \
    --output "$EVAL/kinematics_visual.json"
```

Synthetic tests check known FK, fixed offsets, analytical columns, frame conventions and 100 random finite-difference Jacobians. The MuJoCo validator sets root and joint positions, calls `mj_forward` (no stepping), compares FK to the wrist body's native pose composed with the URDF fixed TCP offset, and compares the analytical Jacobian to both central differences and native `mj_jac` evaluated at the same TCP point. The offset is shared with the URDF reference, not independently validated by an MJCF site. A separate TF/site check can be added if needed. Random configurations are within the intersection of URDF and MJCF joint limits, but are not necessarily collision-free. No traction runtime is needed for kinematic validation. Thresholds are 1e-5 m position, 1e-5 rotation Frobenius norm, 1e-6 finite-difference Jacobian maximum absolute entry error, and 1e-5 native Jacobian maximum absolute entry error. Jacobian entries have mixed units, so the scalar maximum is a numerical verification tolerance, not a physical tracking metric.

The next milestone, only after these checks pass, is weighted damped least-squares differential IK with Cartesian error feedback and limit handling. The phase does not yet implement IK, motion control, collision avoidance or simulator integration beyond the MuJoCo reference validator.
