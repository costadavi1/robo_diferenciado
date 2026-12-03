# robo_diferenciado

[Video de demonstração](https://drive.google.com/drive/folders/1syCPZHdjPtJNkbOvRwk7hsM3rc8peKvN?usp=drive_link)

Stereo visual odometry for ROS 2, designed for mobile-robot simulations in
**Gazebo Fortress**. The node subscribes to a stereo camera pair and publishes
the robot odometry (`nav_msgs/Odometry`), a path for visualization and,
optionally, the `odom → base_link` transform.

## How it works

The algorithm is a keyframe-based, feature-tracking pipeline (see
`stereo_visual_odometry/vo_core.py`, which has no ROS dependency):

1. **Keyframe creation** – Shi-Tomasi corners are detected in the left image and
   matched to the right image with KLT. Matches that violate the epipolar
   constraint (rectified images) or have an invalid disparity are discarded, and
   the remaining points are triangulated (`Z = fx·B / d`).
2. **Tracking** – the points are tracked frame to frame with pyramidal KLT and a
   forward-backward consistency check.
3. **Pose estimation** – the pose relative to the keyframe is computed with
   PnP + RANSAC and refined with Levenberg-Marquardt on the inliers.
4. **Keyframe policy** – a new keyframe is created when few points remain
   tracked or when the motion with respect to the keyframe exceeds a distance
   or angle threshold. This reduces drift when the robot is slow or stopped.
5. **Failure handling** – if tracking fails or the motion between consecutive
   frames is implausible, the last pose is held, the covariance is inflated and
   a new keyframe is created from the current frame.
6. **Output** – the camera pose is transformed to `base_link` using the camera
   extrinsics (`cam_xyz`, `cam_rpy`).
## Requirements
- Ubuntu 22.04
- ROS2 Humble
- Gazebo Fortress
- Python 3.10
## Installation
```bash
sudo apt install python3-numpy python3-opencv python3-matplotlib \
  ros-humble-message-filters ros-humble-tf2-ros \
  ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-geometry-msgs \
  ros-humble-rosbag2
```

## Running
Launch simulation:
```bash
ros2 launch robo_diferenciado diff_drive.launch.py
```
Run Visual Odometry node:
```bash
ros2 run robo_diferenciado stereo_vo_node.py --ros-args -p use_sim_time:=true
```
Drive robot with the keyboard:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r /cmd_vel:=/diff_drive_controller/cmd_vel
```

![Demo](media/demo.gif)

## Odometry analysis

The script `src/odom_error_analysis.py` compares the wheel odometry (`/odom`) and
the visual odometry (`/stereo_vo/odom`) against the Gazebo ground truth
(`/gz/diff_drive/odometry`) using a recorded rosbag.

### 1. Record a bag
With the simulation, the VO node and the teleop running, record only the three
topics used by the script:
```bash
ros2 bag record --use-sim-time -o odom_bag /gz/diff_drive/odometry /odom /stereo_vo/odom
```
Drive the robot, then stop the recording with `Ctrl+C`. The `-o` folder must
not already exist, so use a new name for each recording.

### 2. Run the analysis
Source ROS 2 (the script needs `rosbag2_py` and `rclpy`) and run it from the
`src` folder:
```bash
source /opt/ros/humble/setup.bash
cd src
python3 odom_error_analysis.py ../odom_bag --bag-time
```

| Option | Description |
|---|---|
| `--bag-time` | Use the bag recording time instead of `header.stamp`. Needed if some topic has zeroed or mismatched stamps (the script prints each topic's time range at the start, so you can check). |
| `--storage mcap` | Use it if the bag was recorded in `mcap` (default is `sqlite3`). |
| `--gt <topic>` | Ground truth topic (default `/gz/diff_drive/odometry`). |
| `--est <a> <b>` | The two estimator topics (default `/odom /stereo_vo/odom`). |

### 3. Read the results
Each estimator is aligned to the ground truth at the first pose, and the script
prints a table with:

| Metric | Meaning |
|---|---|
| ATE RMSE (m) | Position error over the whole trajectory |
| yaw RMSE (deg) | Orientation error |
| final error (m) | Distance between the last estimated pose and the ground truth |
| drift (%) | Final error divided by the total distance traveled |

A plot with the aligned trajectories is also shown.

## Results

![Trajectories](media/trajectories.jpeg)

Ground-truth distance traveled: 15.42 m.

| Estimator | ATE RMSE (m) | yaw RMSE (deg) | final error (m) | drift (%) |
|---|---|---|---|---|
| `/odom` (wheels) | 0.380 | 5.28 | 0.660 | 4.28 |
| `/stereo_vo/odom` (VO) | **0.132** | **2.42** | **0.046** | **0.30** |
