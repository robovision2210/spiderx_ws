# SpiderX System Architecture

The status of every component is tracked in [`../STATUS.md`](../STATUS.md).

## 1. Packages

| Package | Build type | Role | Launch files |
|---|---|---|---|
| `spiderx_description` | ament_cmake | CAD URDF/xacro (source of truth), meshes, Fortress world, Gazebo↔ROS bridge config, legacy Classic config | `fortress.launch.py`, `display.launch.py` |
| `spiderx_bringup` | ament_cmake | Top-level entry points only; composes other packages | `fortress*.launch.py` (simulation), `real_robot.launch.py` (hardware) |
| `spiderx_controller` | ament_cmake + python | Leg/joint groups, poses, soft limits, kinematics, gaits, locomotion node, teleop, leg odometry, Nav2 command adapter | `controller.launch.py` (started by the simulation launches) |
| `spiderx_mapping` | ament_cmake | SLAM Toolbox configs and launch | `slam.launch.py` (hardware placeholder) |
| `spiderx_localization` | ament_cmake | EKF and AMCL configs and launches | `local_localization.launch.py`, `global_localization.launch.py` (hardware placeholders) |
| `spiderx_navigation` | ament_cmake | Nav2 per-server configs, behavior tree, launch | `navigation.launch.py` (hardware placeholder) |
| `spiderx_firmware` | ament_cmake | Real-hardware layer: RPLidar launch; servo bridge (**virtual servos only**); servo map and IMU templates | `lidar.launch.py` (hardware only), `servo_bench.launch.py` (virtual servos) |
| `spiderx_scripts` | ament_python | Diagnostics: `read_lidar`, `read_joint_states` | `ros2 run` |

Dependency direction:

- `bringup` → `description` + `controller`, for the M7–M9 launches also `localization`, `mapping` and `navigation`; `firmware` only for `real_robot.launch.py`
- `scripts` → `controller` (it reads the leg configuration)
- `bringup` never starts the hardware launch files of mapping, localization and navigation. Its
  simulation launches (M7–M9) use their configuration files.

## 2. Simulation data flow (verified)

```
 spiderx.urdf.xacro ──xacro sim_backend:=fortress──► robot_state_publisher ──► /robot_description
                                                            ▲         │
                                                            │         └──► /tf, /tf_static
                                                  /joint_states
                                                            │
 ┌──────── Gazebo Fortress (ign gazebo via ros_gz_sim) ────────┐      ┌──── ros_gz_bridge ────┐
 │ world: spiderx_fortress.sdf  (Physics, Sensors/ogre2, ...)  │      │ fortress_bridge.yaml  │
 │ model: spiderx (spawned by ros_gz_sim create)               │─gz──►│ /clock                │──► ROS 2
 │   gpu_lidar on lidar_link   → /spiderx/scan                 │      │ /spiderx/scan → /scan │
 │   JointStatePublisher       → /spiderx/joint_states         │      │ → /joint_states       │
 └─────────────────────────────────────────────────────────────┘      └───────────────────────┘
```

## 3. TF tree

```
[map → odom]                     M8–M9 simulation launches only: slam_toolbox or AMCL → EKF
  └─ dummy_link                  URDF root (identical pose to base_link)
      └─ base_link               CAD body frame: +y = front, +x = right, +z = up (not REP-103)
          ├─ lidar_link          (0.051, −0.045, 0.141), yaw +90° → +x = robot front
          ├─ base_footprint      navigation:=true only: REP-103 frame (+x = front) at the foot centroid
          ├─ imu_link            navigation:=true only: simulated IMU
          ├─ top_1
          └─ b_s{1..4}_1 → hip → holders → thigh → foot   (4 legs, 3 revolute joints each)
```

- In simulation, `odom → dummy_link` comes from the EKF (M7) and `map → odom` from slam_toolbox (M8) or
  AMCL (M9). **On hardware neither exists yet.**
- The odometry must target `dummy_link`, the URDF root. Targeting `base_link` would give it two parents.
- **Fixed-base simulation only (M6.1-A, `fortress_m61a_fixed_base.launch.py`).** The wrapper adds a
  root `world` and a static `world → dummy_link` at the mounting transform (provisionally z 0.125 m).
  The model is spawned at the identity, so this `world` IS the Gazebo world. That launch must never
  run together with the odometry stack.

## 4. Topics

| Topic | Type | Producer | Status |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | Gazebo `gpu_lidar` (sim) / RPLidar driver (hardware) | Verified in sim |
| `/joint_states` | `sensor_msgs/JointState` | Gazebo `JointStatePublisher` | Verified in sim |
| `/clock` | `rosgraph_msgs/Clock` | Gazebo | Verified in sim |
| `/tf`, `/tf_static`, `/robot_description` | | `robot_state_publisher` | Verified |
| `/cmd_vel` | `geometry_msgs/Twist` | `m55_teleop_keyboard` (M5.5); Nav2 through `spiderx_nav_cmd_adapter` (M9) | Consumed by `spiderx_locomotion` (M5.5), which runs in **shadow mode** in every pushed build: forward/reverse, lateral rejected; yaw only with `--turning` ([M5.5](M55_KEYBOARD_WALKING.md)) |
| `/spiderx/leg_odometry` | `nav_msgs/Odometry` | `spiderx_leg_odometry` (M7) | Verified in sim |
| `/imu/data` | `sensor_msgs/Imu` | simulated IMU (M7) | Verified in sim; no real IMU |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF (M7) | Verified in sim |

## 5. Control architecture (simulation; dispatch disabled in every pushed build)

```
/cmd_vel ─► cmd_vel→gait bridge ─► gait generator ─► foot targets (base_link)
                                                          │
                                           leg IK (per leg, sign table)
                                                          │
                                  joint targets ─► leg_trajectory_controller (ros2_control)
                                                          │
                          gz_ros2_control (sim)  /  servo bridge (virtual servos only today)
                                                          │
                                   /joint_states ─► leg odometry ─► EKF ─► odom → dummy_link
```

Results and how to run it: [`M7_M9_SIMULATION_RESULTS.md`](M7_M9_SIMULATION_RESULTS.md). What is still
open: [`../STATUS.md`](../STATUS.md#at-a-glance-2026-12-23).
