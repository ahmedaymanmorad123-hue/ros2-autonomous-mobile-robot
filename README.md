# Autonomous Mobile Robot (AMR) – ROS 2 Graduation Project

**Robotics for Professionals Diploma | Robotics Corner**  
**Environment:** Ubuntu 26.04 LTS · ROS 2 Lyrical Luth · Gazebo Sim (Jetty) · Nav2 · `ros2_control` · `robot_localization` · `slam_toolbox`

A complete, modular, and experimentally validated autonomous navigation stack for a differential-drive Autonomous Mobile Robot (AMR) operating in a complex warehouse simulation. The project fulfills all mandatory simulation requirements—including parameterized XACRO robot modeling, realistic noisy encoders and IMU sensor fusion (EKF), a custom challenging SDF world, SLAM mapping, AMCL localization, and high-precision Nav2 autonomous navigation—plus Bonus Challenge 4.5 (Global Path Smoothing & Velocity Smoothing).

---

## 1. System Architecture

### 1.1 High-Level Data & Transform Pipeline

```text
+---------------------------------------------------------------------------------+
|                         Gazebo Sim (complex_warehouse.sdf)                      |
|  Physics (4ms) · 2D LiDAR (360°) · Noisy IMU · RGB Camera · Dynamic Obstacle    |
+--------------------+------------------------------------+-----------------------+
                     | ros_gz_bridge                      | gz_ros2_control
                     v                                    v
        /clock, /scan, /imu,                   controller_manager (50 Hz)
        /camera/image_raw,                     ├── joint_state_broadcaster -> /joint_states
        /camera/camera_info                    └── diff_drive_controller   -> /diff_drive_controller/odom
                                                                           <- /diff_drive_controller/cmd_vel
                                                          |
                                                          v
                                                noisy_encoder_node (C++)
                                                ├── /joint_states/noisy (Gaussian pos/vel noise)
                                                └── /odom/noisy (Noisy twist + drifting pose)
                                                          |
                                        +-----------------+------------------+
                                        | /odom/noisy (vx, vy, vyaw)         | /imu (vyaw)
                                        v                                    v
                                  +------------------------------------------------+
                                  |  ekf_filter_node (robot_localization, 20 Hz)   |
                                  |  -> /odometry/filtered  &  TF: odom -> base_link|
                                  +-----------------------+------------------------+
                                                          |
                     +------------------------------------+------------------------------------+
                     | Mapping Mode (SLAM)                                                     | Navigation Mode (Nav2)
                     v                                                                         v
          slam_toolbox (online_async)                                              map_server + amcl (TF: map -> odom)
          -> /map  &  TF: map -> odom                                                          |
          -> warehouse_map.pgm / .yaml                                                         v
                                                                              bt_navigator + planner_server (A*)
                                                                              + smoother_server (SimpleSmoother)
                                                                              + controller_server (RegulatedPurePursuit)
                                                                              -> /cmd_vel_nav -> velocity_smoother
                                                                              -> /diff_drive_controller/cmd_vel
```

### 1.2 TF Coordinate Tree (REP 103)

```text
map
 └── odom                   (published by slam_toolbox in SLAM mode, or amcl in Nav2 mode)
      └── base_link         (published by ekf_filter_node fusing /odom/noisy + /imu)
           ├── left_wheel           (continuous joint, axis +Y)
           ├── right_wheel          (continuous joint, axis +Y)
           ├── caster_wheel         (fixed joint, zero friction in Gazebo)
           ├── laser_frame          (fixed joint, 360° 2D LiDAR)
           ├── imu_link             (fixed joint, noisy 6-DOF IMU)
           └── camera_link          (fixed joint)
                └── camera_optical_frame (REP 103 optical convention)
```

---

## 2. Repository Structure

```text
amr_grad_ws/
├── .gitignore
├── README.md
├── docs/
│   ├── TECHNICAL_REPORT.md        # Concise Markdown technical report
│   ├── TECHNICAL_REPORT.pdf       # Print-ready PDF technical report
│   ├── demo/
│   │   └── ROS2_AMR_Graduation_Project_Demo.mp4  # 5-minute demonstration video (720p HD)
│   └── images/
│       └── warehouse_map.png      # Preview of the generated SLAM occupancy map
└── src/
    ├── amr_description/           # Parameterized XACRO/URDF, sensors, ros2_control, RViz display
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── urdf/
    │   │   ├── amr_robot.urdf.xacro
    │   │   ├── amr_properties.xacro
    │   │   ├── amr_sensors.xacro
    │   │   └── amr_ros2_control.xacro
    │   ├── rviz/display.rviz
    │   └── launch/display.launch.py
    ├── amr_simulation/            # Custom 22m x 18m complex SDF world, Gazebo & bridge launch
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── worlds/complex_warehouse.sdf
    │   ├── config/bridge.yaml
    │   └── launch/simulation.launch.py
    ├── amr_control/               # ros2_control config, noisy encoder C++ node, EKF sensor fusion
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── config/
    │   │   ├── controllers.yaml
    │   │   └── ekf.yaml
    │   ├── src/noisy_encoder_node.cpp
    │   └── launch/control.launch.py
    ├── amr_navigation/            # SLAM Toolbox, AMCL, Nav2 params, saved maps, RViz config
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── config/
    │   │   ├── mapper_params_online_async.yaml
    │   │   └── nav2_params.yaml
    │   ├── maps/
    │   │   ├── warehouse_map.pgm
    │   │   └── warehouse_map.yaml
    │   ├── rviz/nav2.rviz
    │   └── launch/
    │       ├── slam.launch.py
    │       ├── localization.launch.py
    │       └── navigation.launch.py
    └── amr_bringup/               # Unified top-level system bringup launch files
        ├── CMakeLists.txt
        ├── package.xml
        └── launch/
            ├── slam_bringup.launch.py
            └── nav_bringup.launch.py
```

---

## 3. Custom Complex Warehouse World & SLAM Map

`complex_warehouse.sdf` (`22m × 18m`) incorporates every required navigation robustness challenge:
- **Long, Featureless Corridor:** `9.5 m` smooth hallway (`x = 2.0..11.5 m`, `y = ±1.6 m`).
- **Symmetric Areas:** North wing mirrored pillars (`x = ±3.5 m, y = 5.5 m`) and central divider (`x = 0.0 m`).
- **Narrow Passage:** Enclosed south dividing wall with a single `1.05 m` doorway chokepoint at `(0.0, -4.5)`.
- **Dynamic Obstacle:** `dynamic_obstacle_cart` continuously oscillating along `y = 2.8 m` via Gazebo's `TrajectoryFollower` plugin.
- **Varying Floor Textures:** Distinct visual floor zones across the corridor, north symmetric bay, and south hub.
- **Static Obstacles:** Pallets and crates distributed across the west, east, and south wings.

![Generated Warehouse SLAM Map](docs/images/warehouse_map.png)

---

## 4. Setup & Installation

### 4.1 Prerequisites
- Ubuntu 26.04 LTS with **ROS 2 Lyrical Luth** desktop installed.

### 4.2 Install Required ROS 2 Packages

```bash
sudo apt install -y \
  ros-lyrical-xacro \
  ros-lyrical-joint-state-publisher-gui \
  ros-lyrical-ros-gz-sim \
  ros-lyrical-ros-gz-bridge \
  ros-lyrical-ros2-control \
  ros-lyrical-ros2-controllers \
  ros-lyrical-gz-ros2-control \
  ros-lyrical-robot-localization \
  ros-lyrical-slam-toolbox \
  ros-lyrical-nav2-bringup
```

### 4.3 Build the Workspace

```bash
source /opt/ros/lyrical/setup.bash
cd ~/amr_grad_ws
colcon build
source install/setup.bash
```

---

## 5. Step-by-Step Launch & Demonstration

Always source ROS 2 and the workspace in every new terminal:

```bash
source /opt/ros/lyrical/setup.bash
source ~/amr_grad_ws/install/setup.bash
```

### 5.1 Visualize Robot URDF Model in RViz2

```bash
ros2 launch amr_description display.launch.py
```

### 5.2 Build the Map with SLAM (`slam_toolbox`)

1. **Terminal 1 – Launch Simulation, Control, EKF, SLAM, and RViz2:**
   ```bash
   ros2 launch amr_bringup slam_bringup.launch.py
   ```
2. **Terminal 2 – Drive the Robot Manually (`teleop_twist_keyboard`):**
   ```bash
   source /opt/ros/lyrical/setup.bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard \
     --ros-args -r /cmd_vel:=/diff_drive_controller/cmd_vel -p stamped:=true
   ```
3. **Terminal 3 – Save the Map (while Terminal 1 is still running):**
   ```bash
   source /opt/ros/lyrical/setup.bash
   ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
     "{name: {data: '${HOME}/amr_grad_ws/src/amr_navigation/maps/warehouse_map'}}"
   ```
   *(Or via `map_saver_cli`: `ros2 run nav2_map_server map_saver_cli -f ~/amr_grad_ws/src/amr_navigation/maps/warehouse_map --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0`)*

### 5.3 Autonomous Navigation (AMCL Localization + Nav2)

1. **Launch Full Navigation Bringup:**
   ```bash
   ros2 launch amr_bringup nav_bringup.launch.py
   ```
   *(Optional low-CPU mode without Gazebo 3D GUI: `ros2 launch amr_bringup nav_bringup.launch.py gz_args:="-r -s"`)*

2. **Send Autonomous Goals:**
   - **In RViz2:** Click **2D Goal Pose** in the top toolbar, click any free destination on the map (including behind the narrow passage or inside the long corridor), drag to set orientation, and release.
   - **Via CLI:**
     ```bash
     ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
       "{pose: {header: {frame_id: map}, pose: {position: {x: 7.5, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}"
     ```

---

## 6. Verified Benchmark Performance

| Test Mission | Target Pose `(x, y, yaw)` | Result | Time | Position Error | Heading Error |
|---|---|---|---|---|---|
| 1. Narrow Passage (1.05 m) → South Wing | `(2.50, -6.20, 0.0°)` | `SUCCEEDED` | `18.4 s` | `7.6 cm` | `4.3°` |
| 2. Narrow Passage + Dynamic Obstacle → NW Symmetric Wing | `(-3.00, 4.00, 90.0°)` | `SUCCEEDED` | `30.3 s` | `9.5 cm` | `0.6°` |
| 3. Central Hub → Deep Long Featureless Corridor | `(7.50, 0.00, 0.0°)` | `SUCCEEDED` | `20.9 s` | `7.5 cm` | `0.9°` |

- **EKF Sensor Fusion Verification:** During corridor traversal, `/odom/noisy` drifted to `y = -2.175 m` under simulated encoder & yaw noise, while `/odometry/filtered` (EKF fusing `/odom/noisy` + `/imu`) remained stable at `y = -0.0001 m`.
- **Runtime Reliability:** `0 [ERROR]` and `0 [FATAL]` messages during clean boot and multi-room execution.

---

## 7. Demonstration Video

Click the thumbnail below to **watch the full 4:46 HD demonstration video directly in your browser** (Gazebo 3D world, real-time SLAM mapping, AMCL localization, and 3-room autonomous navigation):

[![Watch Demonstration Video](docs/images/demo_video_thumbnail.png)](https://drive.google.com/file/d/1d-F5ym_QaXNteShyV2ye8MFbNQs0Gii7/view)

- **Watch Online (Google Drive HD Stream):** [Play Demonstration Video](https://drive.google.com/file/d/1d-F5ym_QaXNteShyV2ye8MFbNQs0Gii7/view)
- **Direct Download (MP4, 6.8 MB):** [Download ROS2_AMR_Graduation_Project_Demo.mp4](https://github.com/ahmedaymanmorad123-hue/ros2-autonomous-mobile-robot/raw/main/docs/demo/ROS2_AMR_Graduation_Project_Demo.mp4)
