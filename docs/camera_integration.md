# D435i-style RGB-D camera integration

The camera pair is opt-in (`enable_cameras:=true`) to retain the original camera-free robot and control baselines. Both camera housings use a simplified 90 × 25 × 25 mm box with 75 g nominal mass and approximate uniform-box inertia. The mounting bracket, cable, detailed lens geometry, actual stereo baseline, distortion, IR projection, noise and D435i IMU are not modelled. Mounts are provisional; inspect clearance and views before using them for learning.

The shared `ridgeback_ur5_description/urdf/sensors/d435i.json` defines two ideal registered RGB-D cameras at 320 × 180, 69° horizontal FOV, 20 Hz Gazebo update rate, and nominal 0.05–5 m range. The depth FOV is intentionally cropped/matched to RGB instead of representing the native D435i stereo FOV. MuJoCo renders on demand; its physical near/far clipping is global, and the capture utility masks depth beyond the requested range. ROS optical coordinates are x right, y down, z forward; MuJoCo camera local coordinates are x right, y up, -z forward.

## Install

Extract the integration bundle outside the repository. From that extracted directory:

```bash
python apply_camera_integration.py --repo ~/ros2_ws/src/ros2_mobile_manipulator
python apply_camera_integration.py --repo ~/ros2_ws/src/ros2_mobile_manipulator --apply
```

The first command is a dry run. Review the diff after applying. The patch expects the previously inspected source layout; it refuses ambiguous anchors or conflicting new files. No git operations are performed.

## Gazebo Fortress

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --base-paths src/ros2_mobile_manipulator/ridgeback_description src/ros2_mobile_manipulator/robotiq_description src/ros2_mobile_manipulator/ur5_robotiq_description src/ros2_mobile_manipulator/ridgeback_ur5_description src/ros2_mobile_manipulator/ridgeback_ur5_gazebo
source install/setup.bash
ros2 launch ridgeback_ur5_gazebo mobile_manipulator.launch.py enable_cameras:=true
```

Use your existing `--install-base install_mobile` and `source install_mobile/local_setup.bash` instead if that is the active overlay. The world now loads the Fortress Sensors system. In a separate sourced ROS terminal, from the repository root:

```bash
ign topic -l | grep d435i
ros2 topic list | grep d435i
ros2 topic hz /wrist_d435i/image
ros2 topic echo /wrist_d435i/camera_info --once
ros2 run tf2_ros tf2_echo ur_arm_tool0 wrist_d435i_optical_frame
ros2 run tf2_ros tf2_echo base_link base_d435i_optical_frame
python scripts/validate_gazebo_cameras.py
```

Expected native topics are `/base_d435i/{image,depth_image,camera_info}` and `/wrist_d435i/{image,depth_image,camera_info}`. If your Fortress minor version publishes different topic names, use `ign topic -l` and adjust the bridge mapping. Camera header frame handling varies across releases; the validator intentionally fails if headers do not match the URDF optical frames. Do not assume a scoped Gazebo sensor name is a valid ROS TF optical frame. If needed, inspect bridge version support for `override_frame_id` (one bridge node per camera), or add a dedicated optical-header relay after confirming the sensor axes. Do not mark the optical-frame test passed until it actually passes.

Use `ros2 run rqt_image_view rqt_image_view` to inspect both RGB and depth topics (install the Humble package if needed). Move the arm slowly through a collision-checked pose and check that the wrist image changes while the base image remains approximately static. The empty world may lack sufficient features; add a clearly visible target in the camera field of view. The validator requires identical RGB/depth/CameraInfo timestamps; if your Fortress version publishes CameraInfo at a different cadence, investigate before relaxing synchronization rules.

## Portable asset generation

From the repository root with the ROS overlay sourced:

```bash
mkdir -p assets/ridgeback_ur5_camera/urdf
xacro "$(ros2 pkg prefix --share ridgeback_ur5_description)/urdf/ridgeback_ur5_description.urdf.xacro" sim_ignition:=false ridgeback_legacy_gazebo:=false ridgeback_accessories:=false enable_cameras:=true > assets/ridgeback_ur5_camera/urdf/ridgeback_ur5.urdf
python scripts/export_urdf.py --input assets/ridgeback_ur5_camera/urdf/ridgeback_ur5.urdf --output-dir assets/ridgeback_ur5_camera/portable
check_urdf assets/ridgeback_ur5_camera/portable/ridgeback_ur5.urdf
python scripts/convert_to_mjcf.py --input assets/ridgeback_ur5_camera/portable/ridgeback_ur5.urdf
python scripts/convert_to_mjcf.py --input assets/ridgeback_ur5_camera/portable/ridgeback_ur5.urdf --visuals
```

A separate output directory preserves the previous camera-free asset and its evaluation baseline. The converter traverses fixed URDF joints to the surviving MJCF body and inserts both named cameras after fixed-body fusion. Both variants should retain the seven actuators, five mimic constraints, nq=24 and nv=23. The total mass should increase by 0.150 kg, to approximately 217.327 kg. The original mass preservation check remains unchanged.

## MuJoCo validation

```bash
python scripts/validate_mujoco_cameras.py --model assets/ridgeback_ur5_camera/portable/ridgeback_ur5_physics.xml --urdf assets/ridgeback_ur5_camera/portable/ridgeback_ur5.urdf --geometry-only --output outputs/evaluations/cameras/mujoco_physics
python scripts/validate_mujoco_cameras.py --model assets/ridgeback_ur5_camera/portable/ridgeback_ur5.xml --urdf assets/ridgeback_ur5_camera/portable/ridgeback_ur5.urdf --output outputs/evaluations/cameras/mujoco_visual
```

The visual capture requires a working OpenGL context and Pillow (`pip install pillow`). If headless GPU rendering is supported, run with `MUJOCO_GL=egl` before the command. The physics-only check does not require rendering. The validator checks extrinsics at home, after base translation, and after wrist rotation; saves RGB PNG, depth preview PNG, and metric depth NPZ with validity mask and pinhole intrinsics. A valid capture is not proof of accurate metric depth: a known-distance target and cross-simulator reprojection test are follow-up steps.

Repeat the existing arm and gripper regression experiments on the camera-enabled model before declaring dynamic equivalence. The added masses and collision geometry change the robot, so the old validation does not automatically transfer. In particular, verify camera housing clearance during the entire trajectory.

```bash
python scripts/track_arm.py --model assets/ridgeback_ur5_camera/portable/ridgeback_ur5_physics.xml --controller pd_gravity --output outputs/evaluations/cameras/arm/metrics.json
python scripts/track_gripper.py --model assets/ridgeback_ur5_camera/portable/ridgeback_ur5_physics.xml --output outputs/evaluations/cameras/gripper/metrics.json
```

## Remaining work

- Verify optical TF and RGB-D topic names with the installed Fortress version.
- Validate physical mounting clearance and view coverage, including gripper occlusion.
- Measure depth scale against a known target and verify cross-simulator reprojection at matched poses.
- Import the camera-enabled URDF into Isaac Sim; instantiate native cameras using the same config and optical extrinsics. Rendering remains opt-in for initial proprioceptive RL.
- Add realistic sensor noise, calibration, and optional IMU only when needed.
