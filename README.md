# robo_diferenciado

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
sudo apt install python3-numpy python3-opencv \
  ros-humble-message-filters ros-humble-tf2-ros \
  ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-geometry-msgs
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

## Results

### Video demonstration
