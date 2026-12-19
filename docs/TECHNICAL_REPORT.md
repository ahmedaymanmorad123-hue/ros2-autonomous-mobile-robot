# Technical Report – Autonomous Mobile Robot (AMR) Graduation Project

**Diploma:** Robotics for Professionals Diploma – Robotics Corner  
**Framework:** ROS 2 Lyrical Luth · Gazebo Sim (Jetty) · `ros2_control` · `robot_localization` · `slam_toolbox` · Nav2  

---

## 1. Executive Summary

This report documents the complete design, implementation, parameter tuning, and experimental validation of an autonomous differential-drive mobile robot (AMR) navigation system built in **ROS 2 Lyrical Luth** and simulated in **Gazebo Sim (Jetty)**. All mandatory simulation requirements from the graduation project specification—along with Bonus Challenge 4.5 (global path smoothing and velocity smoothing)—were implemented across five modular `ament_cmake` packages following the Robotics Corner course methodology.

---

## 2. Requirements Traceability Matrix

| Specification Section | Requirement | Implementation Artifact | Verification Status |
|---|---|---|---|
| **2.1 Robot Modeling** | Parameterized XACRO differential-drive robot (2 drive wheels + caster) | `amr_description/urdf/amr_robot.urdf.xacro`, `amr_properties.xacro` | Verified (`check_urdf`: 0 errors) |
| **2.1 Sensors** | 2D LiDAR, noisy IMU, and RGB Camera | `amr_description/urdf/amr_sensors.xacro`, `amr_simulation/config/bridge.yaml` | Verified (`/scan`, `/imu`, `/camera/image_raw`) |
| **2.1 & 2.4 Complex World** | Corridors, symmetric areas, narrow passage, dynamic obstacle, floor zones | `amr_simulation/worlds/complex_warehouse.sdf` | Verified in Gazebo Sim & SLAM map |
| **2.2 Control & Encoders** | `ros2_control` diff drive + noisy joint states + noisy odometry | `amr_control/config/controllers.yaml`, `src/noisy_encoder_node.cpp` | Verified (`/joint_states/noisy`, `/odom/noisy`) |
| **2.2 Sensor Fusion** | EKF fusing noisy odometry + IMU -> `odom -> base_link` TF | `amr_control/config/ekf.yaml`, `launch/control.launch.py` | Verified (drift rejected from `-2.175 m` to `-0.0001 m`) |
| **2.3 SLAM Mapping** | Persistent occupancy grid map via ROS 2 SLAM | `amr_navigation/config/mapper_params_online_async.yaml`, `maps/warehouse_map.*` | Verified (`443 × 404` clean map @ `0.05 m/pix`) |
| **2.3 Localization** | AMCL localization in saved map | `amr_navigation/launch/localization.launch.py`, `config/nav2_params.yaml` | Verified (`map -> odom -> base_link` TF active) |
| **2.3 Path Planning** | Nav2 autonomous navigation, obstacle avoidance, dynamic replanning | `amr_navigation/launch/navigation.launch.py`, `amr_bringup/launch/nav_bringup.launch.py` | Verified (`3/3` multi-room benchmark goals `SUCCEEDED`) |
| **4.5 Bonus Smoothing** | Global path smoothing (`SimpleSmoother`) & velocity smoothing (`VelocitySmoother`) | `amr_navigation/config/nav2_params.yaml`, `navigation.launch.py` | Verified (`velocity_smoother -> diff_drive_controller`) |

---

## 3. Implementation Stages

### Stage 1: Parameterized Robot Modeling (`amr_description`)
The robot model follows REP 103 (`+X` forward, `+Y` left, `+Z` up) and is split into four modular XACRO files:
- **`amr_properties.xacro`:** Centralizes chassis (`0.44 × 0.30 × 0.10 m`, `5.0 kg`), drive wheel (`r = 0.065 m`, separation `0.34 m`, `0.4 kg`), caster (`r = 0.035 m`, `0.2 kg`), sensor mounting coordinates, inertia macros (`box_inertia`, `cylinder_inertia`, `sphere_inertia`), and materials.
- **`amr_robot.urdf.xacro`:** Builds a multi-deck industrial chassis (lower body, silver top deck, blue front bumper accent, LiDAR pedestal), two continuous-joint drive wheels with metallic hubs (`mu1 = mu2 = 1.2`), and a rear frictionless passive caster (`mu1 = mu2 = 0.0`).
- **`amr_sensors.xacro`:**
  - **2D LiDAR (`laser_frame`):** 360° `gpu_lidar`, `360` samples, `0.12–12.0 m` range at `10 Hz`, Gaussian range noise (`stddev = 0.01 m`).
  - **IMU (`imu_link`):** `25 Hz` 6-DOF IMU with Gaussian noise and bias on angular velocity (`stddev = 0.002 rad/s`, `bias = 0.0001`) and linear acceleration (`stddev = 0.017 m/s²`, `bias = 0.01`).
  - **Camera (`camera_link` / `camera_optical_frame`):** Front-mounted RGB camera publishing `/camera/image_raw` and `/camera/camera_info`.
- **`amr_ros2_control.xacro`:** Configures `gz_ros2_control/GazeboSimSystem` with velocity command interfaces (`[-25, 25] rad/s`) and position/velocity state interfaces on both drive wheels.

### Stage 2: Custom Complex SDF World (`amr_simulation`)
`complex_warehouse.sdf` models a `22 m × 18 m` indoor facility engineered to stress-test SLAM, AMCL, and Nav2:
1. **Long Featureless Corridor:** `9.5 m` smooth hallway (`x = 2.0..11.5 m`, `y = ±1.6 m`) challenging longitudinal scan matching.
2. **Symmetric Areas:** North wing containing mirrored pillars (`x = ±3.5 m, y = 5.5 m`) and a central divider (`x = 0.0 m`).
3. **Narrow Passage:** Enclosed south wall spanning the full width with a single `1.05 m` doorway at `(0.0, -4.5)` into the south wing.
4. **Dynamic Obstacle:** `dynamic_obstacle_cart` driven by Gazebo's `TrajectoryFollower` plugin oscillating across `y = 2.8 m` with tuned friction (`mu = 0.12`) and velocity damping (`linear = 1.5`) for smooth, bounded motion.
5. **Varying Floor Textures:** Distinct colored floor zones across the corridor, north bay, and south hub.

`simulation.launch.py` launches Gazebo Jetty via `ros_gz_sim`, spawns `amr_robot` from `/robot_description`, and bridges `/clock`, `/scan`, `/imu`, `/camera/image_raw`, and `/camera/camera_info` via `ros_gz_bridge`.

### Stage 3: Control, Noisy Encoders & EKF Sensor Fusion (`amr_control`)
- **`ros2_control` (`controllers.yaml`):** Runs `controller_manager` at `50 Hz` with `joint_state_broadcaster` and `diff_drive_controller` (`use_stamped_vel: true`, `enable_odom_tf: false`, max linear velocity `1.0 m/s`, max angular velocity `2.5 rad/s`). `control.launch.py` sequences the two spawners using `OnProcessExit` to eliminate controller switch lock contention.
- **Noisy Encoder Simulation (`noisy_encoder_node.cpp`):** Subscribes to `/joint_states` and `/diff_drive_controller/odom`, injecting Gaussian noise (`joint_pos_stddev = 0.005`, `joint_vel_stddev = 0.02`, `odom_vx_stddev = 0.015`, `odom_vyaw_stddev = 0.03`), integrating noisy velocities into a realistically drifting pose on `/odom/noisy`, and publishing `/joint_states/noisy` and `/odom/noisy` with matched covariance matrices.
- **EKF Sensor Fusion (`ekf.yaml`):** Managed by `nav2_lifecycle_manager` (since `ekf_node` is a LifecycleNode in ROS 2 Lyrical). Fuses `/odom/noisy` (`vx`, `vy`, `vyaw`) with `/imu` (`vyaw`) at `20 Hz` to publish `/odometry/filtered` and the `odom -> base_link` TF. Linear acceleration `ax` from the noisy IMU was excluded after initial tests showed stationary integration drift (`0.33 m`), eliminating stationary drift completely (`< 0.001 m`).

### Stage 4: SLAM, AMCL Localization & Nav2 (`amr_navigation`, `amr_bringup`)
- **SLAM Mapping:** `slam_toolbox` (`online_async_launch.py`) mapped the full `22 m × 18 m` facility at `0.05 m` resolution during a 17-waypoint exploration sweep, producing `warehouse_map.pgm` (`443 × 404` pixels) with straight walls, a crisp `1.05 m` narrow passage, and post-processed removal of isolated dynamic-obstacle trail specks (`151` pixels).
- **AMCL Localization:** Configured with `DifferentialMotionModel`, tuned motion noise (`alpha1..4 = 0.06`), `90` beams, and tight update thresholds (`update_min_d/a = 0.10`).
- **Nav2 Stack & Smoothing (Bonus 4.5):** Uses `NavfnPlanner` (`use_astar: true`, `allow_unknown: false`), `SimpleSmoother`, `RegulatedPurePursuitController` (`desired_linear_vel: 0.75 m/s`, lookahead `0.25–0.70 m`, curvature and cost-proximity velocity regulation, collision lookahead, `xy/yaw_goal_tolerance: 0.08`), and `VelocitySmoother` wired directly to `/diff_drive_controller/cmd_vel` via `SetRemap(src="/cmd_vel_smoothed", dst="/diff_drive_controller/cmd_vel")`.

---

## 4. Key Engineering Challenges Solved

1. **ROS 2 Lyrical API Differences:** Migrated CMake to `target_link_libraries` (replacing removed `ament_target_dependencies`), passed `--param-file` explicitly to `diff_drive_controller` spawner, added `nav2_lifecycle_manager` for `ekf_filter_node`, and configured `enable_stamped_cmd_vel: true` and `error_code_name_prefixes`.
2. **RViz2 Goal Tool Timeout:** Replaced `nav2_rviz_plugins/GoalTool` (which failed on VM load due to its hardcoded `100 ms` client timeout) with standard `rviz_default_plugins/SetGoal` (`2D Goal Pose`) publishing directly to `/goal_pose`.
3. **Behavior Tree Mid-Mission Timeout (`error_code: 107`):** Raised `bt_navigator`'s `default_server_timeout` from the course default `20 ms` to `2000 ms`, eliminating premature aborts during replanning under GUI CPU load.
4. **VirtualBox Real-Time Performance:** Disabled Gazebo shadows, set physics step to `4 ms`, replaced 3D `VoxelLayer` with 2D `ObstacleLayer` in `local_costmap`, and switched from DWB to `RegulatedPurePursuitController`, substantially improving responsiveness while preserving accuracy.

---

## 5. Experimental Verification & Benchmark Results

All tests were executed end-to-end in ROS 2 Lyrical + Gazebo Sim (Jetty):
- **Build & Static Checks:** `colcon build` succeeded for all 5 packages (`0` errors); `check_urdf` passed (`0` errors); `0` sensor deprecation warnings.
- **Clean Boot & Pipeline Verification:** Verified sequential activation of `ekf_filter_node`, `joint_state_broadcaster`, `diff_drive_controller`, `map_server`, `amcl`, and all 7 Nav2 servers with `0 [ERROR]` / `0 [FATAL]` logs, and verified `velocity_smoother -> /diff_drive_controller/cmd_vel` 1-to-1 wiring.
- **EKF Sensor Fusion Accuracy:** Under simulated encoder noise, `/odom/noisy` drifted to `y = -2.175 m` while `/odometry/filtered` stayed locked at `y = -0.0001 m`.
- **3-Goal Multi-Room Autonomous Navigation Benchmark (`3/3 SUCCEEDED`, `0` errors):**

| Mission | Destination `(x, y, yaw)` | Status | Duration | Position Error | Heading Error |
|---|---|---|---|---|---|
| 1. Narrow Passage → South Wing | `(2.50, -6.20, 0.0°)` | `SUCCEEDED` | `18.4 s` | `7.6 cm` | `4.3°` |
| 2. Narrow Passage + Dynamic Obstacle → NW Symmetric Wing | `(-3.00, 4.00, 90.0°)` | `SUCCEEDED` | `30.3 s` | `9.5 cm` | `0.6°` |
| 3. Central Hub → Long Featureless Corridor | `(7.50, 0.00, 0.0°)` | `SUCCEEDED` | `20.9 s` | `7.5 cm` | `0.9°` |

---

## 6. Conclusion

The completed system demonstrates reliable, high-precision autonomous navigation (`< 10 cm` positional error and `< 4.5°` heading error across multi-room missions) in a challenging simulated warehouse environment, fulfilling all mandatory graduation project requirements and Bonus Challenge 4.5.
