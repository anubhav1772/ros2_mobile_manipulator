# ROS 2 Mobile Manipulator

A ROS 2-based mobile manipulation platform integrating the Clearpath Ridgeback omnidirectional base, Universal Robots UR5 manipulator, Robotiq 2F-85 gripper, RealSense D435i RGB-D cameras, and a Velodyne VLP-16 3D LiDAR.

The platform provides a foundation for cross-simulator robot modelling, whole-body mobile manipulation, and robot learning. The long-term goal is language-conditioned object search, semantic navigation, and coordinated grasping through reinforcement learning and Vision-Language-Action (VLA) policies.

<h2>Cross-Simulator Visualization</h2>

<table>
  <tr>
    <th>Gazebo / Ignition</th>
    <th>MuJoCo</th>
  </tr>
  <tr>
    <td width="50%"><img src="docs/media/gazebo_perception_orbit.gif" width="100%" alt="Gazebo mobile manipulator"></td>
    <td width="50%"><img src="docs/media/mujoco_perception_orbit.gif" width="100%" alt="MuJoCo mobile manipulator"></td>
  </tr>
</table>

The perception-enabled configuration includes both RGB-D cameras and the elevated VLP-16 housing and pedestal. MuJoCo LiDAR geometry does not yet provide simulated scan observations.

## Features

- Configurable URDF/Xacro robot description and ROS 2 joint trajectory controllers.
- Standalone UR5 and mobile manipulator simulation in Ignition Gazebo Fortress.
- Omnidirectional base velocity control in Gazebo and portable URDF-to-MJCF asset generation.
- Material-preserving mesh conversion, separate collision geometries, torque actuators, and gripper mimic constraints.
- Joint-space PD control, optional arm gravity compensation, and velocity-aware quintic trajectories.
- Independently configurable front and wrist RGB-D cameras and an elevated Velodyne VLP-16 LiDAR in Gazebo.
- Forward-facing nominal manipulator pose and explicit sensor optical frames.
- Standalone RViz multisensor visualization and a configurable Gazebo perception test world.
- Quantitative evaluation of free-space trajectories, gripper synchronization, RGB-D depth, LiDAR range accuracy and configuration-dependent occlusion.

## Platform and Simulator Support

| Component | Specification |
|---|---|
| Mobile base | Clearpath Ridgeback |
| Manipulator | UR5 (6 actuated joints) |
| Gripper | Robotiq 2F-85 (1 independent actuator) |
| RGB-D | Two Intel RealSense D435i cameras, 320 × 180 |
| 3D LiDAR | Velodyne VLP-16 Puck, 16 channels (Gazebo) |
| ROS environment | Ubuntu 22.04 / ROS 2 Humble |

| Simulator | Format | Support |
|---|---|---|
| Ignition Gazebo Fortress | URDF / SDF | Base velocity control, arm/gripper trajectories, RGB-D and GPU LiDAR (initial quantitative validation complete) |
| MuJoCo | MJCF | Floating-base dynamics, arm/gripper torque control, RGB-D and perception-equipped visual model; LiDAR ray casting pending |
| Isaac Sim / Isaac Lab | USD | Planned |

Gazebo currently uses direct model velocity control for the base, rather than explicit mecanum wheel actuation. The MuJoCo base is passive. The perception-enabled URDF has been exported and the visual MJCF has been loaded in MuJoCo; final sensor-frame and dynamics regression checks remain pending. ROS 2 Jazzy / Gazebo Harmonic compatibility has not been validated.

## 1. Gazebo Simulation

### Workspace Setup

Install ROS 2 Humble, Ignition Gazebo Fortress, the ROS–Gazebo bridge, `ign_ros2_control`, ROS 2 controllers, and robot description dependencies. Robot descriptions require `ur_description`, `realsense2_description` and `velodyne_description`; the standalone launch also imports `moveit_configs_utils`. Some package manifests retain legacy or newer Gazebo dependency names, so additional Humble-specific dependency setup may be necessary.

```bash
source /opt/ros/humble/setup.bash
sudo apt install ros-humble-velodyne-description
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/anubhav1772/ros2_mobile_manipulator.git
cd ~/ros2_ws
# Source existing dependencies if this workspace already has an underlay.
[ ! -f install/setup.bash ] || source install/setup.bash

colcon build --symlink-install \
    --build-base build_mobile --install-base install_mobile \
    --base-paths src/ros2_mobile_manipulator/ridgeback_description \
                 src/ros2_mobile_manipulator/robotiq_description \
                 src/ros2_mobile_manipulator/ur5_robotiq_description \
                 src/ros2_mobile_manipulator/ridgeback_ur5_description \
                 src/ros2_mobile_manipulator/ridgeback_ur5_gazebo

source install_mobile/local_setup.bash
cd src/ros2_mobile_manipulator
```

Explicit package paths avoid colcon stopping at the repository's root-level package manifest. If dependencies are installed in an existing `~/ros2_ws/install` underlay, source it before building the mobile overlay. When rebuilding over already sourced copies of these packages, colcon may require `--allow-overriding` with the affected package names.

In every new ROS terminal, source the environments in this order:

```bash
source /opt/ros/humble/setup.bash
# Optional: existing dependency underlay, if present
[ ! -f ~/ros2_ws/install/setup.bash ] || source ~/ros2_ws/install/setup.bash
source ~/ros2_ws/install_mobile/local_setup.bash

# Confirm that the current descriptions take precedence over older packages.
for pkg in ridgeback_description ur5_robotiq_description ridgeback_ur5_description robotiq_description; do
    ros2 pkg prefix --share "$pkg"
done
```

All four package paths should resolve to `install_mobile`. Resolving an older description can produce duplicate UR5 links or an incorrect initial pose. Run subsequent commands from `~/ros2_ws/src/ros2_mobile_manipulator`.

### Launch

```bash
# Standalone fixed-base UR5 and gripper
ros2 launch ridgeback_ur5_gazebo bringup.launch.py

# Mobile manipulator without perception sensors (default)
ros2 launch ridgeback_ur5_gazebo mobile_manipulator.launch.py

# Mobile manipulator with both RGB-D cameras and 3D LiDAR
ros2 launch ridgeback_ur5_gazebo mobile_manipulator.launch.py \
    enable_base_camera:=true enable_wrist_camera:=true enable_3d_lidar:=true

# In a separate, sourced terminal: RViz perception configuration
ros2 launch ridgeback_ur5_gazebo rviz.launch.py
```

| Launch argument | Default | Function |
|---|---|---|
| `enable_cameras` | `false` | Backward-compatible default for both cameras |
| `enable_base_camera` | `enable_cameras` | Front RGB-D camera |
| `enable_wrist_camera` | `enable_cameras` | Wrist RGB-D camera |
| `enable_3d_lidar` | `false` | Velodyne VLP-16 sensor |
| `world` | `empty_world.sdf` (installed path) | SDF environment path |
| `orientation_yaw` | `0.0` | Initial robot world heading (rad) |

Sensors can be enabled separately. Robot spawning is delayed by 20 seconds to mitigate Gazebo startup timeouts; this is a temporary timing-based workaround.

### Robot Control

The base frame uses +X forward, +Y left and +Z up. The nominal UR5 configuration uses a shoulder pan angle of −π/2, aligning the gripper and wrist camera with the forward direction. The initial joint configuration is shared with the standalone arm in `ur5_robotiq_description/config/ur5/initial_positions.yaml`. The front lights mesh has positive X coordinates, confirming the physical front of the chassis. The Gazebo GUI viewpoint is independent of the robot heading; use TF rather than screen appearance to verify orientation.

```bash
# Base velocity: forward, lateral, angular, stop (separate commands)
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {y: 0.1}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.2}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

# UR5 joint trajectory
ros2 action send_goal /manipulator_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: ['ur_arm_shoulder_pan_joint', 'ur_arm_shoulder_lift_joint', 'ur_arm_elbow_joint', 'ur_arm_wrist_1_joint', 'ur_arm_wrist_2_joint', 'ur_arm_wrist_3_joint'], points: [{positions: [0.0, -0.5, 0.5, 0.0, 1.0, 0.0], time_from_start: {sec: 2}}]}}"

# Gripper trajectory (0.0 rad open; 0.7929 rad nominal closed)
ros2 action send_goal /robotiq_2f85_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: ['robotiq_85_left_knuckle_joint'], points: [{positions: [0.2], time_from_start: {sec: 2}}]}}"

# Diagnostics
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /ridgeback/gripper_joint_states --once
```

## 2. Portable Assets and MuJoCo

The canonical Xacro description is expanded into a portable URDF with relative mesh paths, then converted to MJCF. The converter merges fixed links, preserves mass and visual materials, restores gripper mimic relationships as equality constraints, and generates torque actuators and camera transforms. The LiDAR scanning frame must be restored as a fixed MJCF site (`front_lidar`) after fixed-link fusion; verify the site in both generated models before implementing ray casting.

```bash
pip install mujoco numpy trimesh
sudo apt install assimp-utils
```

Use a Python virtual environment. The generated MJCF assets and runtime scripts do not require a sourced ROS workspace; URDF regeneration does.

### Asset Generation

The historical variants are retained as regression baselines alongside the latest perception-enabled model:

| Directory under `assets/` | Configuration |
|---|---|
| `ridgeback_ur5/` | Camera-free control baseline |
| `ridgeback_ur5_camera/` | Earlier camera-enabled robot (before front camera relocation and LiDAR integration) |
| `ridgeback_ur5_perception/` | Relocated base camera, wrist camera and VLP-16 with separate cylindrical pedestal |

Generate the perception-enabled model with the correct ROS workspace overlay sourced:

```bash
ASSET=assets/ridgeback_ur5_perception
mkdir -p "$ASSET/urdf"

xacro "$(ros2 pkg prefix --share ridgeback_ur5_description)/urdf/ridgeback_ur5_description.urdf.xacro" \
    sim_ignition:=false ridgeback_legacy_gazebo:=false \
    ridgeback_accessories:=false \
    enable_base_camera:=true enable_wrist_camera:=true enable_3d_lidar:=true \
    > "$ASSET/urdf/ridgeback_ur5.urdf"
check_urdf "$ASSET/urdf/ridgeback_ur5.urdf"

python scripts/export_urdf.py \
    --input "$ASSET/urdf/ridgeback_ur5.urdf" --output-dir "$ASSET/portable"
check_urdf "$ASSET/portable/ridgeback_ur5.urdf"

python scripts/convert_to_mjcf.py --input "$ASSET/portable/ridgeback_ur5.urdf"
python scripts/convert_to_mjcf.py --input "$ASSET/portable/ridgeback_ur5.urdf" --visuals
```

This produces `ridgeback_ur5_physics.xml` and `ridgeback_ur5.xml` in `portable/`. Both expanded and portable perception URDFs passed `check_urdf`: 76 links, 75 joints, no duplicate names, and total URDF mass of 218.358264 kg. The exporter copies complete mesh directories; inspect generated assets and preserve all referenced mesh, material, texture and licence files before versioning them.

Use a separate output directory with both camera and LiDAR flags disabled to generate a sensor-free model. The current Xacro geometry is not identical to historical baselines. Native MuJoCo initialization does not read ROS 2 control initial positions: the perception model's nominal shoulder pan is −π/2, and the recording/runtime initializer must set it explicitly. Do not change joint origins to set a home pose.

### Visualization

```bash
python -m mujoco.viewer --mjcf=assets/ridgeback_ur5_perception/portable/ridgeback_ur5.xml
```

| MJCF parameter | Camera-free baseline | Earlier RGB-D baseline |
|---|---:|---:|
| Robot mass (kg) | 217.177 | 217.488 |
| Generalized positions / velocities | 24 / 23 | 24 / 23 |
| Torque actuators | 7 | 7 |
| Gripper equality constraints | 5 | 5 |
| Cameras | 0 | 2 |

These MJCF counts refer to the historical models. The new perception URDF has the same movable joint topology; confirm mass preservation, actuator/equality counts, camera extrinsics and the `front_lidar` site in the generated MJCF before claiming full cross-simulator validation.

### Orbit Recordings

For a stationary Gazebo recording, use the empty world, wait for the controllers to settle, close RViz, and pause physics if the GUI recorder works in wall-clock mode. Start the recorder after the orbit script positions the camera; press Enter to begin.

```bash
python scripts/record_gazebo_orbit.py --radius 1.15 --height 1.05 \
    --target-z 0.70 --steps 60 --interval 0.80

python scripts/record_mujoco_orbit.py \
    --model assets/ridgeback_ur5_perception/portable/ridgeback_ur5.xml \
    --output docs/media/mujoco_perception_orbit.mp4 \
    --width 1920 --height 1080 --fps 30 --duration 12 \
    --distance 1.8 --elevation -17 --target-z 0.70
```

Save the Gazebo recording as `docs/media/gazebo_perception_orbit.mp4`. Ensure that the MuJoCo initializer uses the forward-facing nominal arm pose. Gazebo camera service timeouts can interrupt recording; reduce GUI load and retry the same pose rather than skipping it. For GIF conversion (requires FFmpeg):

```bash
ffmpeg -y -i docs/media/gazebo_perception_orbit.mp4 \
    -vf "setpts=0.2*PTS,fps=20,scale=800:-2:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse" \
    -loop 0 docs/media/gazebo_perception_orbit.gif
ffmpeg -y -i docs/media/mujoco_perception_orbit.mp4 \
    -vf "fps=20,scale=800:-2:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse" \
    -loop 0 docs/media/mujoco_perception_orbit.gif
```

Adjust playback speed to match the actual recording duration and increase camera distance if the robot is cropped.

## 3. Control and Trajectory Validation

The MuJoCo controller uses joint-space PD feedback with torque saturation and optional gravity compensation for the six UR5 joints:

```math
\tau = \mathrm{clip}\left(K_p(q_d-q)+K_d(\dot q_d-\dot q)+g_{\mathrm{arm}}(q),\tau_{\min},\tau_{\max}\right)
```

The gravity term is zero in pure PD mode. In gravity-compensated mode, it is obtained from MuJoCo's bias forces at zero generalized velocity. Quintic position and velocity references are generated with velocity-aware movement durations. The base remains passive in these experiments.

```bash
BASE=assets/ridgeback_ur5/portable
CAM=assets/ridgeback_ur5_camera/portable

# Home-position dynamics
python scripts/simulate_mjcf.py --model "$BASE/ridgeback_ur5_physics.xml" --headless --duration 10

# Earlier camera-enabled unloaded gripper cycle
python scripts/track_gripper.py --model "$CAM/ridgeback_ur5.xml" --viewer \
    --output outputs/evaluations/cameras/gripper/metrics.json

# Original six-joint UR5 trajectory: pure PD baseline (tracking criteria fail)
python scripts/track_arm.py --model "$BASE/ridgeback_ur5_physics.xml" --controller pd \
    --output outputs/evaluations/arm/pd/metrics.json \
    --trajectory outputs/evaluations/arm/pd/trajectory.npz

# Same trajectory with gravity compensation
python scripts/track_arm.py --model "$BASE/ridgeback_ur5_physics.xml" --controller pd_gravity \
    --output outputs/evaluations/arm/pd_gravity/metrics.json \
    --trajectory outputs/evaluations/arm/pd_gravity/trajectory.npz
```

### Validation Results

| Experiment | Measured result | Status |
|---|---|---|
| UR5 coordinated tracking, pure PD (baseline) | Peak error 0.199388 rad | Failed |
| UR5 coordinated tracking, PD + gravity (baseline) | Peak error 0.002311 rad | Passed |
| Gripper cycle (camera-free baseline) | RMSE 7.34 × 10⁻⁵ rad | Passed |
| Gripper cycle (earlier RGB-D baseline) | RMSE 6.45 × 10⁻⁵ rad; peak mimic residual 7.10 × 10⁻⁶ rad | Passed |

Gravity compensation reduced the maximum arm tracking error by 98.84% on the original camera-free model without gain retuning. The earlier camera-enabled gripper cycle completed with no unexpected internal contacts, joint-limit violations, or actuator saturation. Results are available in [`outputs/evaluations/`](outputs/evaluations/).

These are unloaded, free-space tests, not loaded grasping or real-hardware validation. Arm regression on the earlier RGB-D model and dynamics validation of the new sensor configuration remain pending.

## 4. Perception

The front RGB-D camera supports semantic exploration, the LiDAR provides geometric observations, and the wrist RGB-D camera supports local object localization and grasping. Semantic mapping, navigation and learned manipulation are planned.

| Sensor | Mount | Nominal configuration |
|---|---|---|
| Front D435i | Upper front chassis face | +X, 10° upward; 69° horizontal FOV |
| Wrist D435i | UR5 wrist | Forward, 25° downward in nominal pose |
| Velodyne VLP-16 | Elevated front deck | 360° horizontal, −15° to +15° vertical; 16 × 720 samples at 10 Hz |

The LiDAR uses VLP-16 description meshes and native Gazebo GPU scanning with a simulation range of 0.15–20 m. The housing (0.83 kg) and cylindrical pedestal (0.15 kg) have separate approximate inertia tensors and a combined mass of 0.98 kg. The scanning origin is `[0.38, 0, 0.445]` m in `base_link`. The housing collision geometry and inertia are approximations. RGB-D sensing is idealized rather than a physical stereo/infrared model; the LiDAR does not reproduce hardware firing sequences or packet-level behavior.

### Gazebo Sensor Interfaces

| Topic | ROS message |
|---|---|
| `/base_d435i/image`, `/wrist_d435i/image` | `sensor_msgs/msg/Image` |
| `/base_d435i/depth_image`, `/wrist_d435i/depth_image` | `sensor_msgs/msg/Image` |
| `/base_d435i/camera_info`, `/wrist_d435i/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `/front_lidar/points` | `sensor_msgs/msg/PointCloud2` |

```bash
ros2 run rqt_image_view rqt_image_view
ros2 topic echo /front_lidar/points --once --field header
ros2 topic hz /front_lidar/points
ros2 run tf2_ros tf2_echo base_link front_lidar_link
```

The standalone RViz launch uses a saved perception configuration (`ridgeback_ur5_gazebo/rviz/perception.rviz`). The nominal gripper and both camera directions have been verified via TF. The LiDAR point cloud is organized as 720 × 16 rays in `front_lidar_link`.

### Quantitative Gazebo Perception Validation

Launch the controlled world containing three static planar targets. Keep the default spawn position and yaw, and allow the arm to settle at its nominal pose.

```bash
ros2 launch ridgeback_ur5_gazebo mobile_manipulator.launch.py \
    world:="$(ros2 pkg prefix --share ridgeback_ur5_gazebo)/worlds/perception_test_world.sdf" \
    enable_base_camera:=true enable_wrist_camera:=true enable_3d_lidar:=true
```

In a separate sourced terminal, run:

```bash
python scripts/validate_gazebo_lidar.py --scans 20 --timeout 60 --tolerance 0.03 \
    --output outputs/evaluations/lidar/gazebo/metrics.json
python scripts/validate_gazebo_cameras.py --timeout 60 \
    --output outputs/evaluations/cameras/gazebo_perception
```

| Test | Measured result | Status |
|---|---|---|
| LiDAR front panel | Worst per-scan P95 absolute range error: 1.201 mm | Passed |
| LiDAR left panel | Worst per-scan P95 absolute range error: 1.019 mm | Passed |
| LiDAR right panel | Worst per-scan P95 absolute range error: 1.013 mm | Passed |
| LiDAR target hit coverage | 100% across all 20 scans for all three panels | Passed |
| LiDAR publication rate | 10 Hz simulation time; 2.27 Hz wall time in test | Recorded |
| Base and wrist RGB-D | Image dimensions, encodings, synchronization, optical frames and intrinsics | Passed |
| Base RGB-D planar depth | RMSE 0.727 mm; P95 absolute error 0.737 mm; 100% ROI coverage | Passed |
| Base camera differential occlusion | No changed returns among 11,520 nominal rays (7,228 comparable valid returns) | Passed for tested pose |
| Arm configuration comparison | 1,330 changed rays (11.55%); no detected changes in forward ±45° | Characterized |

The planar depth result was obtained from a central 21 × 21 pixel ROI of the saved base RGB-D observation. For the panel at world X = 2.4 m, camera optical origin X = 0.50826836 m and 10° upward pitch, the expected optical-axis depth is `(2.4 - 0.50826836) / (cos(pitch) + sin(pitch) * (v - cy) / fy)`. This is a single stationary capture, not a wrist depth-accuracy or hardware calibration test.

### Differential LiDAR Occlusion

Capture 20 stationary scans with both cameras enabled:

```bash
OCC=outputs/evaluations/lidar/occlusion
python scripts/validate_lidar_occlusion.py capture --scans 20 \
    --output "$OCC/cameras_enabled.npz"
```

Restart the same test world with `enable_base_camera:=false`, keeping the wrist camera and LiDAR enabled and the robot pose unchanged. Capture and compare:

```bash
python scripts/validate_lidar_occlusion.py capture --scans 20 \
    --output "$OCC/base_camera_disabled.npz"
python scripts/validate_lidar_occlusion.py compare \
    --baseline "$OCC/base_camera_disabled.npz" --candidate "$OCC/cameras_enabled.npz" \
    --tolerance 0.03 --output "$OCC/base_camera_metrics.json"
```

For the arm comparison, restart with both cameras enabled, command the nominal pose except for shoulder pan = 0 rad using the trajectory interface above, wait for settling, and capture:

```bash
python scripts/validate_lidar_occlusion.py capture --scans 20 --output "$OCC/arm_side.npz"
python scripts/validate_lidar_occlusion.py compare \
    --baseline "$OCC/cameras_enabled.npz" --candidate "$OCC/arm_side.npz" \
    --tolerance 0.03 --output "$OCC/arm_side_metrics.json"
```

The occlusion test measures repeatable changes between configurations at 30 mm tolerance; it does not prove absolute visibility. The 4,292 rays without returns in both camera configurations are unobservable. The arm comparison changed 224 returns to closer, 410 to farther, lost 436 and gained 260; these changes are not all confirmed occlusions. All reported range and depth results are for idealized simulation, not physical sensor performance. Full-arm workspace analysis, self-filtering and sensor-noise modelling remain future work. See `outputs/evaluations/` for the recorded reports.

### Previous RGB-D Validation

The following previews and metrics correspond to the earlier MuJoCo camera-enabled model, not the relocated front camera and LiDAR-equipped Gazebo model.

<table>
  <tr><th>Base camera</th><th>Wrist camera</th></tr>
  <tr>
    <td width="50%"><img src="outputs/evaluations/cameras/mujoco_visual/base_d435i_rgb.png" width="100%" alt="Base RGB observation"></td>
    <td width="50%"><img src="outputs/evaluations/cameras/mujoco_visual/wrist_d435i_rgb.png" width="100%" alt="Wrist RGB observation"></td>
  </tr>
  <tr>
    <td><img src="outputs/evaluations/cameras/mujoco_visual/base_d435i_depth_preview.png" width="100%" alt="Base depth preview"></td>
    <td><img src="outputs/evaluations/cameras/mujoco_visual/wrist_d435i_depth_preview.png" width="100%" alt="Wrist depth preview"></td>
  </tr>
</table>

```bash
python scripts/validate_mujoco_cameras.py \
    --model assets/ridgeback_ur5_camera/portable/ridgeback_ur5.xml \
    --urdf assets/ridgeback_ur5_camera/portable/ridgeback_ur5.urdf \
    --output outputs/evaluations/cameras/mujoco_visual
```

| Validation | Result |
|---|---|
| Gazebo and MuJoCo RGB-D capture | Passed |
| MuJoCo camera extrinsic preservation | Passed (numerical precision) |
| Wrist camera clearance from moving gripper | 65.41 mm |
| Wrist camera clearance from complete gripper assembly | 15.02 mm |

Clearance was evaluated at 201 sampled gripper configurations using the simplified collision geometries, with a provisional 5 mm acceptance threshold. This is not a continuous collision guarantee or full-arm workspace validation.

See [Camera Integration](docs/camera_integration.md) for the earlier camera configuration and validation procedures and [camera evaluation results](outputs/evaluations/cameras/) for recorded metrics.

## Repository Structure

```text
ridgeback_description/          # Mobile base description
ridgeback_ur5_description/      # Combined robot and sensors
ridgeback_ur5_gazebo/           # Simulation and controllers
ur5_robotiq_description/        # Arm and gripper integration
robotiq_description/            # Gripper description
assets/                         # Portable robot assets and test objects
scripts/                        # Conversion, control and validation
outputs/evaluations/            # Quantitative experiment results
docs/                           # Integration documentation and media
```

## Development Roadmap

- [x] Integrated robot description and ROS 2/Gazebo simulation.
- [x] Portable URDF and MuJoCo MJCF generation.
- [x] Joint-space control, gravity compensation and free-space trajectory validation.
- [x] Base and wrist RGB-D integration across Gazebo and MuJoCo (initial configuration).
- [x] Velodyne VLP-16 description and Gazebo sensor integration.
- [x] Standalone RViz, controlled perception environment and initial Gazebo range/depth/occlusion validation.
- [x] Perception-enabled portable URDF and visual MJCF generation.
- [ ] Final MuJoCo sensor-frame checks, LiDAR ray casting and dynamics/controller regression.
- [ ] Mecanum wheel actuation, odometry and whole-body kinematics.
- [ ] Cartesian control, coordinated mobile manipulation and grasping.
- [ ] Isaac Sim / Isaac Lab integration and cross-simulator evaluation.
- [ ] Reinforcement learning, teleoperation and imitation learning.
- [ ] Language-conditioned object search, semantic navigation, world models and VLA policies.

## Acknowledgements

This platform builds upon robot descriptions, meshes and software from Clearpath Robotics, Universal Robots, Robotiq, Intel RealSense, Velodyne, the upstream `velodyne_description` maintainers, and the ROS community. Third-party assets remain subject to their respective upstream licences and attribution requirements.
