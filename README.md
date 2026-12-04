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
    <td width="50%"><img src="docs/media/gazebo_orbit.gif" width="100%" alt="Gazebo mobile manipulator"></td>
    <td width="50%"><img src="docs/media/mujoco_orbit.gif" width="100%" alt="MuJoCo mobile manipulator"></td>
  </tr>
</table>

Recordings show previously generated robot configurations.

## Features

- Configurable URDF/Xacro robot description and ROS 2 joint trajectory controllers.
- Standalone UR5 and mobile manipulator simulation in Ignition Gazebo Fortress.
- Omnidirectional base velocity control in Gazebo and portable URDF-to-MJCF asset generation.
- Material-preserving mesh conversion, separate collision geometries, torque actuators, and gripper mimic constraints.
- Joint-space PD control, optional arm gravity compensation, and velocity-aware quintic trajectories.
- Independently configurable front and wrist RGB-D cameras and an elevated Velodyne VLP-16 LiDAR in Gazebo.
- Forward-facing nominal manipulator pose and explicit sensor optical frames.
- Quantitative evaluation of free-space trajectories, gripper synchronization, camera extrinsics, and camera–gripper clearance.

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
| Ignition Gazebo Fortress | URDF / SDF | Base velocity control, arm/gripper trajectories, RGB-D and GPU LiDAR (integration; validation pending) |
| MuJoCo | MJCF | Floating-base dynamics, arm/gripper torque control and RGB-D (earlier assets) |
| Isaac Sim / Isaac Lab | USD | Planned |

Gazebo currently uses direct model velocity control for the base, rather than explicit mecanum wheel actuation. The MuJoCo base is passive. The updated LiDAR-equipped Gazebo description has not yet been exported to MuJoCo. ROS 2 Jazzy / Gazebo Harmonic compatibility has not been validated.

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

colcon build --symlink-install \
    --base-paths src/ros2_mobile_manipulator/ridgeback_description \
                 src/ros2_mobile_manipulator/robotiq_description \
                 src/ros2_mobile_manipulator/ur5_robotiq_description \
                 src/ros2_mobile_manipulator/ridgeback_ur5_description \
                 src/ros2_mobile_manipulator/ridgeback_ur5_gazebo

source install/setup.bash
cd src/ros2_mobile_manipulator
```

Explicit package paths avoid colcon stopping at the repository's root-level package manifest. Source the workspace in each new ROS terminal (or source the corresponding overlay if using custom build/install directories). Run subsequent commands from the repository root.

### Launch

```bash
# Standalone fixed-base UR5 and gripper
ros2 launch ridgeback_ur5_gazebo bringup.launch.py

# Mobile manipulator without perception sensors (default)
ros2 launch ridgeback_ur5_gazebo mobile_manipulator.launch.py

# Mobile manipulator with both RGB-D cameras and 3D LiDAR
ros2 launch ridgeback_ur5_gazebo mobile_manipulator.launch.py \
    enable_base_camera:=true enable_wrist_camera:=true enable_3d_lidar:=true
```

| Launch argument | Default | Function |
|---|---|---|
| `enable_cameras` | `false` | Backward-compatible default for both cameras |
| `enable_base_camera` | `enable_cameras` | Front RGB-D camera |
| `enable_wrist_camera` | `enable_cameras` | Wrist RGB-D camera |
| `enable_3d_lidar` | `false` | Velodyne VLP-16 sensor |

Sensors can be enabled separately. Robot spawning is delayed by 20 seconds to mitigate Gazebo startup timeouts; this is a temporary timing-based workaround.

### Robot Control

The base frame uses +X forward, +Y left and +Z up. The nominal UR5 configuration uses a shoulder pan angle of −π/2, aligning the gripper and wrist camera with the forward direction. The initial joint configuration is shared with the standalone arm.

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

The canonical Xacro description is expanded into a portable URDF with relative mesh paths, then converted to MJCF. The converter preserves mass and visual materials, merges fixed links, restores gripper mimic relationships as equality constraints, and generates torque actuators and camera transforms.

```bash
pip install mujoco numpy trimesh
sudo apt install assimp-utils
```

Use a Python virtual environment. The generated MJCF assets and runtime scripts do not require a sourced ROS workspace; URDF regeneration does.

### Asset Generation

Two previously generated model variants are retained as regression baselines:

| Directory under `assets/` | Configuration |
|---|---|
| `ridgeback_ur5/` | Camera-free control baseline |
| `ridgeback_ur5_camera/` | Earlier camera-enabled robot (before front camera relocation and LiDAR integration) |

To generate a new camera-enabled, LiDAR-free variant with the ROS workspace sourced, use a separate output directory to preserve the validated assets:

```bash
ASSET=assets/ridgeback_ur5_camera_updated
mkdir -p "$ASSET/urdf"

xacro "$(ros2 pkg prefix --share ridgeback_ur5_description)/urdf/ridgeback_ur5_description.urdf.xacro" \
    sim_ignition:=false ridgeback_legacy_gazebo:=false \
    ridgeback_accessories:=false enable_cameras:=true enable_3d_lidar:=false \
    > "$ASSET/urdf/ridgeback_ur5.urdf"

python scripts/export_urdf.py \
    --input "$ASSET/urdf/ridgeback_ur5.urdf" --output-dir "$ASSET/portable"
check_urdf "$ASSET/portable/ridgeback_ur5.urdf"

python scripts/convert_to_mjcf.py --input "$ASSET/portable/ridgeback_ur5.urdf"
python scripts/convert_to_mjcf.py --input "$ASSET/portable/ridgeback_ur5.urdf" --visuals
```

This produces `ridgeback_ur5_physics.xml` and `ridgeback_ur5.xml` in `portable/`. To generate a camera-free model, use a separate output directory and `enable_cameras:=false`. The commands use the current Xacro geometry, not the historical camera mounting. Updated asset generation, LiDAR ray sensing in MuJoCo, and synchronization of the MuJoCo initialization pose with the new ROS home configuration remain pending.

### Visualization

```bash
python scripts/view_mjcf.py --model assets/ridgeback_ur5_camera/portable/ridgeback_ur5.xml
```

| MJCF parameter | Camera-free baseline | Earlier RGB-D baseline |
|---|---:|---:|
| Robot mass (kg) | 217.177 | 217.488 |
| Generalized positions / velocities | 24 / 23 | 24 / 23 |
| Torque actuators | 7 | 7 |
| Gripper equality constraints | 5 | 5 |
| Cameras | 0 | 2 |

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

The LiDAR uses VLP-16 description meshes and native Gazebo GPU scanning with a simulation range of 0.15–20 m. The housing collision geometry, pedestal and inertia are approximations. RGB-D sensing is idealized rather than a physical stereo/infrared model; the LiDAR does not reproduce hardware firing sequences or packet-level behavior.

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

Use RViz2 with a PointCloud2 display to inspect LiDAR observations. The nominal gripper and both camera directions have been verified via TF. LiDAR point-cloud output, mutual sensor occlusion, and arm workspace clearance still require validation.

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
- [ ] Final sensor validation, cross-simulator synchronization and omnidirectional base dynamics.
- [ ] Cartesian control, coordinated mobile manipulation and grasping.
- [ ] Isaac Sim / Isaac Lab integration and cross-simulator evaluation.
- [ ] Reinforcement learning, teleoperation and imitation learning.
- [ ] Language-conditioned object search, semantic navigation, world models and VLA policies.

## Acknowledgements

This platform builds upon robot descriptions, meshes and software from Clearpath Robotics, Universal Robots, Robotiq, Intel RealSense, Velodyne, the upstream `velodyne_description` maintainers, and the ROS community. Third-party assets remain subject to their respective upstream licences and attribution requirements.
