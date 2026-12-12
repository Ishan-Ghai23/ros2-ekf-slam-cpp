# ROS2 EKF-SLAM & Real-Time Telemetry Visualizer

Built from first principles to deeply understand the mathematics of Extended Kalman Filters (EKF) and probabilistic SLAM without relying on external matrix or SLAM libraries. This project implements a 23-state EKF-SLAM system in C++ (rclcpp) alongside a real-time Python (rclpy) live mapping visualizer and automated landmark logger.
## Visual Validation & Results

### 1. Custom Differential-Drive Robot Platform:

![Custom Robot URDF in Gazebo](model.png) 

*Custom differential-drive mobile robot modeled in URDF/Gazebo equipped with wheel encoders (`/odom`) and a top-mounted 2D LiDAR sensor (`/scan`) and front-mounted cameras.*

### 2. Baseline: Raw Odometry & Unfiltered LiDAR Projection:

![Raw Scan Projection Without Data Association](unclean.png) 

*Without probabilistic filtering and landmark association, odometry drift can cause sudden pose jumps while raw LiDAR can create duplicated wall artifacts.*

### 3. EKF-SLAM with Mahalanobis Data Association:

![Live Gazebo Sim, C++ EKF-SLAM Logs, and Python Map Maker GUI](IMG_6311.jpg) 

*Full closed-loop simulation running in Gazebo alongside live C++ EKF-SLAM covariance/Mahalanobis console logs and real-time trajectory/landmark rendering in the Python Map Maker GUI.*

---

## System Architecture

The workspace is structured as a modular 3-node ROS2 pipeline combining low-latency C++ state estimation with interactive Python visualization and logging:

1. **C++ EKF-SLAM Node (`EKF.CPP`)**

   * **Joint State Estimation:** Maintains a 23-element state vector $x = [x, y, \theta, l_{1x}, l_{1y}, \dots, l_{10x}, l_{10y}]^T$ and a $23 \times 23$ covariance matrix $P$, running prediction and correction loops at 10 Hz.
   * **Analytical Jacobians:** Derives and computes the non-linear motion Jacobian ($F$) and range-bearing measurement Jacobian ($H$) directly in C++ (`std::vector`).
   * **Mahalanobis Gating & Landmark Management:** Computes the innovation covariance $S = H P H^T + R$ and Mahalanobis distance $d = \sqrt{y^T S^{-1} y}$ ($d < 2.45$) to associate incoming `/scan` hits with existing landmarks or initialize new ones (with oldest-landmark replacement when capacity is reached).
   * **Published Topics:** `/latest_x`, `/latest_y`, `/latest_range`, `/latest_theta`, `/latest_land`.

2. **Python Ground Control & Live Visualizer (`control2.py`)**

   * **Real-Time Telemetry:** Subscribes to `/odom` and `/latest_*` landmark topics to render robot pose, historical trajectory, and discovered landmarks at 20 Hz using Matplotlib.
   * **Teleoperation & State Control:** Provides keyboard teleoperation (`W/A/D/X/Z` publishing to `/cmd_vel`) and interactive GUI buttons (`Start`, `Pause`, `Stop` publishing to `/flag`).

3. **C++ Landmark Map Logger (`collect_land.cpp`)**

   * Listens to `/flag` state transitions and `/latest_*` EKF outputs, deduplicates confirmed landmark IDs in real time, and exports the final map coordinates to a persistent `.txt` waypoint file upon mission completion.

---

## Quick Start

### Prerequisites

* ROS2 (Humble / Jazzy) with `rclcpp`, `rclpy`, `tf2`, `tf2_geometry_msgs`, and `tf_transformations`
* Gazebo Sim (`gz-sim`)
* Python 3 with `numpy` and `matplotlib`

### Build & Run

```bash
# 1. Clone into your ROS2 workspace src/ directory
cd ~/ros2_ws/src
git clone https://github.com/Ishan-Ghai23/ros2-ekf-slam-cpp.git

# 2. Build both packages
cd ~/ros2_ws
colcon build --packages-select cpp_pubsub my_robot_controller
source install/setup.bash

# 3. Terminal 1: Launch your Gazebo robot simulation publishing /odom and /scan

# 4. Terminal 2: Start the C++ EKF-SLAM node
ros2 run cpp_pubsub ekf_node

# 5. Terminal 3: Start the C++ Landmark Logger
ros2 run cpp_pubsub collect_land

# 6. Terminal 4: Launch the Python Map Maker & Teleop GUI
ros2 run my_robot_controller control2

```
## Controls (`control2.py`)

* **`W` / `X`**: Drive forward / backward
* **`A` / `D`**: Rotate left / right
* **`Z`**: Emergency stop (`0.0` velocity)
* **`Start` / `Pause` / `Stop` Buttons**: Control landmark recording states (`/flag`)

## Known Limitations & Design Trade-offs

This repository is an **active working prototype**, not a finished production SLAM stack. While Mahalanobis gating produces a noticeably cleaner map than raw odometry/scan projection, several deliberate trade-offs and known edge cases remain:

* **Fixed 10-Landmark Sliding Window (Stale State Trade-off):** To avoid unbounded $O(N^2)$ covariance matrix growth and keep memory/compute overhead predictable on lightweight hardware, the state vector is capped at 10 active landmarks ($23 \times 23$ covariance matrix). When capacity is reached, the oldest landmark is evicted meaning previously mapped areas can go stale or be re-initialized if the robot revisits them later.
* **Single-Ray Sampling:** In `scancallback`, the node currently processes the first valid LiDAR hit under 3.0 m per scan rather than clustering full obstacle centroids, which limits feature repeatability in complex environments.
* **Ongoing Tuning:** Sensor noise covariances ($Q$ and $R$) and Jacobian linearization points are actively being refined to further reduce long-horizon trajectory drift.

