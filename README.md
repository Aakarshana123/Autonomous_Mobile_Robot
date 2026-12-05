# Autonomous Warehouse Mobile Robot (AMR) Simulation — ROS 2

## Overview
End-to-end simulation of a differential-drive Autonomous Mobile Robot (AMR) equipped with a 360° 2D LiDAR in ROS 2, Gazebo, and RViz2.

## Key Features
- **2D LiDAR SLAM Mapping:** Generated an occupancy grid map (`warehouse_map.pgm` / `.yaml`) using `slam_toolbox`.
- **Autonomous Navigation (Nav2):** Configured AMCL localization, global path planning, and dynamic local obstacle avoidance via `nav2_bringup`.
- **Custom LiDAR Safety Controller (`amr_safety_controller`):** Python (`rclpy`) node subscribing to `/scan` (`sensor_msgs/LaserScan`) to compute minimum front-cone obstacle clearance, linearly scaling velocity commands on `/cmd_vel` (`geometry_msgs/Twist`) below `0.80 m` and triggering an emergency stop + avoidance rotation below `0.35 m`.

## Repository Structure
- `src/amr_safety_controller/` — Custom ROS 2 Python package for LiDAR-based obstacle detection and `/cmd_vel` speed scaling.
- `maps/` — Saved occupancy grid map files (`.pgm` and `.yaml`) generated via `slam_toolbox`.
- `docs/` — Simulation screenshots from Gazebo and RViz2.

## How to Run
```bash
# 1. Build the workspace
colcon build
source install/setup.bash

# 2. Launch Gazebo simulation
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# 3. Run the custom LiDAR safety controller
ros2 run amr_safety_controller safety_node
