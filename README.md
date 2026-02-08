# amr_nav2_bringup

Minimal and practical Nav2 bringup for AMR simulation or hardware integration.

## What this package includes
- `bringup_slam.launch.py`: SLAM mapping + Nav2.
- `bringup_localization.launch.py`: map-based localization (AMCL) + Nav2.
- `odom_child_frame_fix`: republishes `/odom` to `/odometry/filtered` and fixes `child_frame_id`/optional TF.
- `slam_toolbox_activator`: configures and activates `slam_toolbox` lifecycle node.
- `nav2_activator`: fallback activator for Nav2 lifecycle nodes.
- `robot_description_publisher`: publishes URDF string to `/robot_description` for RViz RobotModel.
- `cmd_vel_to_diff_wheel`: converts `/cmd_vel` (Twist) to `/diff_wheel_cmd` (left/right wheel command).
- `goal_bridge` (optional): forwards `/goal_pose` to Nav2 `NavigateToPose` action.

## Prerequisites
- Ubuntu + ROS 2 Jazzy (or compatible distro).
Install these ROS 2 packages:
- `nav2_bringup`
- `nav2_amcl`
- `nav2_map_server`
- `slam_toolbox`
- `robot_localization`
- `rviz2`

## Build
```bash
cd workspace # amr_ws, nav2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run

### 1) SLAM mode (build map + navigate)

### 2) Localization mode (use existing map + navigate)

### 3) Override RViz config (optional)
```bash
cd amr_ws
./scripts/ros2_env.sh --use-sim-time=true launch amr_nav2_bringup bringup_slam.launch.py use_rviz:=true rviz_config:=$PWD/src/amr_nav2_bringup/config/amr_nav2_map_only.rviz
```

## Required input topics (from simulator/drivers)
- `/odom` (`nav_msgs/Odometry`)
- `/imu` (`sensor_msgs/Imu`, frame_id expected: `sim_imu`)
- `/laser_scan` (`sensor_msgs/LaserScan`, frame_id expected: `sim_lidar`)

## Main output topics
- `/cmd_vel` (`geometry_msgs/Twist`)
- `/diff_wheel_cmd` (`std_msgs/Float64MultiArray`)
- `/robot_description` (`std_msgs/String`, transient local)

## Notes
- You can adjust topic names and behavior in `config/*.yaml`.
- If RViz fails to open in some environments, this launch already sets software OpenGL fallback variables.
