# Whole-Body Mobile Manipulation Framework

A ROS 2-based research platform integrating the Clearpath Ridgeback omnidirectional mobile base, Universal Robots UR5 manipulator, Robotiq 2F-85 gripper, dual Intel RealSense D435i RGB-D cameras, and a Velodyne VLP-16 3D LiDAR.

The framework supports cross-simulator robot modelling, physics-based whole-body Cartesian control, constrained motion optimization, and dynamic collision avoidance. The classical controller provides an experimental baseline for future reinforcement learning (RL), hybrid control, and Vision-Language-Action (VLA) policies.

## Cross-Simulator Visualization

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

## Key Features

- **Robot modelling:** configurable URDF/Xacro descriptions and portable MJCF generation with separate visual and collision geometries, torque actuators, and gripper mimic constraints.
- **Mobile base:** torque-driven Mecanum locomotion with directional traction and encoder-based SE(2) odometry in MuJoCo.
- **Whole-body control:** analytical forward kinematics and Jacobians, weighted damped least-squares IK, constrained differential QP, and closed-loop Cartesian pose tracking.
- **Hierarchical optimization:** posture and manipulability objectives that preserve the primary QP's achieved Cartesian twist and hard constraints.
- **Collision avoidance:** geometry-level clearance policy, native distance Jacobians, tracking-error-aware constraints, braking supervision, and accelerated distance queries using broad-phase filtering and caching.
- **Perception:** configurable front and wrist RGB-D cameras, GPU LiDAR in Gazebo, ray-cast LiDAR in MuJoCo, and RViz visualization.

## Platform and Simulator Support

| Simulator | Status | Capabilities |
|---|---|---|
| Ignition Gazebo Fortress | Supported | ROS 2 control, base velocity commands, RGB-D and GPU LiDAR |
| MuJoCo | Supported | Floating-base dynamics, torque-driven Mecanum and arm control, whole-body QP, collision avoidance, RGB-D and LiDAR |
| Isaac Sim / Isaac Lab | Planned | Vectorized simulation, RL training and cross-simulator policy evaluation |

ROS environment: Ubuntu 22.04 / ROS 2 Humble. The whole-body controller is currently validated in MuJoCo; Gazebo uses direct base velocity control and joint trajectory controllers.

## Whole-Body Control

The controller coordinates three body-frame base velocity commands and six arm
joint velocities using constrained quadratic programming (QP). It incorporates
measured TCP feedback, native geometric Jacobians, joint and velocity limits,
wheel-speed constraints, and optional posture and manipulability optimization.

```mermaid
flowchart TD
    A[Desired TCP Pose] --> C[Whole-Body QP]
    B[Measured Robot State] --> C
    D[Motion and Collision Constraints] --> C

    C --> E[Optional Secondary Optimization]
    E --> F[Safety Supervisor]

    F --> G[Base Twist]
    F --> H[Arm Joint Velocities]

    G --> I[Mecanum Drive Controller]
    H --> J[Joint Reference Integration]

    J --> K[PD + Gravity Compensation]

    I -->|Wheel Torques| L[MuJoCo Dynamics]
    K -->|Arm Torques| L

    L --> B
    L --> M[Clearance Monitoring]
    M --> D
    M --> F
```

The dynamic collision-aware controller incorporates velocity-tracking
uncertainty allowances, acceleration constraints, stopping-distance
estimates, and braking supervision. Physical execution is driven by actuator
torques rather than direct configuration updates.

The nominal simulation rates are 50 Hz for whole-body optimization and
2 kHz for physics and actuator control.

The framework has been validated in MuJoCo through simultaneous base–arm
tracking, Cartesian pose tracking, hierarchical task optimization, and
sampled self-collision and external obstacle avoidance experiments.
Detailed validation procedures and results are maintained separately.

## Quick Start

### ROS 2 / Gazebo

Install ROS 2 Humble, Ignition Gazebo Fortress, ROS–Gazebo bridge, `ign_ros2_control`, ROS 2 controllers, and robot description dependencies (`ur_description`, `realsense2_description`, `velodyne_description`). The standalone launch also requires `moveit_configs_utils`.

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/anubhav1772/ros2_mobile_manipulator.git
cd ~/ros2_ws
[ ! -f install/setup.bash ] || source install/setup.bash

colcon build --symlink-install \
    --build-base build_mobile --install-base install_mobile \
    --base-paths src/ros2_mobile_manipulator/ridgeback_description \
                 src/ros2_mobile_manipulator/robotiq_description \
                 src/ros2_mobile_manipulator/ur5_robotiq_description \
                 src/ros2_mobile_manipulator/ridgeback_ur5_description \
                 src/ros2_mobile_manipulator/ridgeback_ur5_gazebo

source install_mobile/local_setup.bash
```

Explicit package paths avoid discovery issues with the root-level package manifest. Source the same ROS environment and dependency underlay in each new terminal.

```bash
# Perception-enabled mobile manipulator
ros2 launch ridgeback_ur5_gazebo mobile_manipulator.launch.py \
    enable_base_camera:=true enable_wrist_camera:=true enable_3d_lidar:=true

# RViz (separate sourced terminal)
ros2 launch ridgeback_ur5_gazebo rviz.launch.py
```

### MuJoCo Whole-Body Control

From the repository root, use a Python virtual environment with the following dependencies:

```bash
pip install mujoco numpy scipy osqp pyyaml

URDF=assets/ridgeback_ur5_perception_v2/portable/ridgeback_ur5.urdf
DRIVE=assets/ridgeback_ur5_actuated_v2/portable
EVAL=outputs/evaluations/whole_body
```

Run the Mecanum and Cartesian control demonstrations:

```bash
python -m scripts.mecanum.demo --model "$DRIVE/ridgeback_ur5.xml" --case combined

python -m scripts.whole_body.validate_dynamic_cartesian \
    --urdf "$URDF" --model "$DRIVE/ridgeback_ur5.xml" \
    --case combined --viewer --output "$EVAL/dynamic_cartesian_demo"
```

Run the calibrated collision-aware regression (Bash):

```bash
python -m scripts.whole_body.validate_dynamic_collision \
    --urdf "$URDF" \
    --physics "$DRIVE/ridgeback_ur5_physics.xml" \
    --visual "$DRIVE/ridgeback_ur5.xml" \
    --policy configs/collision_policy.final.yaml \
    --config configs/dynamic_collision_controller.calibrated.yaml \
    --case all --compare --broadphase --duration 30 \
    --output "$EVAL/dynamic_collision_regression"
```

Run automated tests:

```bash
python -m unittest discover -s tests -v
```

**Runtime requirement:** the actuated MJCF models require the custom Mecanum traction runtime for locomotion. Loading them into a generic MuJoCo viewer alone does not reproduce the drive dynamics.

## Repository Structure

```text
ridgeback_description/       # Mobile base description
ridgeback_ur5_description/   # Combined robot and sensors
ridgeback_ur5_gazebo/         # Gazebo simulation and ROS 2 controllers
ur5_robotiq_description/      # Arm and gripper integration
robotiq_description/          # Gripper description
assets/                       # Portable URDF / MJCF assets
configs/                      # Collision policies and controller parameters
scripts/
  mecanum/                    # Wheel actuation, traction and odometry
  whole_body/                 # Kinematics, QP, dynamics and collision avoidance
tests/                        # Unit and regression tests
docs/                         # Technical documentation and media
outputs/evaluations/          # Generated evaluation reports and trajectories
```

For additional implementation details, see [Mecanum Drive](docs/mecanum_drive.md), [Camera Integration](docs/camera_integration.md), and the [documentation directory](docs/).

## Current Scope and Limitations

Validation is simulation-based. The Mecanum traction model is a flat-floor approximation; collision clearance is checked at sampled states, and robustness parameters are empirically calibrated. The controller does not guarantee continuous collision safety, global path planning, or hard real-time execution. Hardware deployment, loaded grasping, and learned policies are not yet validated.

## Development Roadmap

- [x] ROS 2/Gazebo simulation and portable MuJoCo robot assets
- [x] RGB-D and 3D LiDAR integration and perception validation
- [x] Torque-driven Mecanum locomotion and encoder odometry
- [x] Whole-body kinematics, constrained IK and dynamic Cartesian control
- [x] Hierarchical posture and manipulability optimization
- [x] Dynamic collision avoidance, braking supervision and sampled regression
- [ ] Isaac Lab integration and cross-simulator dynamics validation
- [ ] Whole-body RL for Cartesian reaching and coordinated mobile manipulation
- [ ] Classical QP versus RL and hybrid safety-filter evaluation
- [ ] Vision-conditioned grasping, semantic navigation and VLA policies

## Acknowledgements

This platform builds upon robot descriptions, meshes and software from Clearpath Robotics, Universal Robots, Robotiq, Intel RealSense, Velodyne, the upstream `velodyne_description` maintainers, and the ROS community. Third-party assets remain subject to their respective upstream licences and attribution requirements.
