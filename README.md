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

## Evaluation worlds

`worlds/eval/` holds seven worlds built to compare the odometry methods. They
all share the same 13 m x 16 m arena, so the path published by
`trajectory_generator` fits in every one, with at least 1.5 m of free space
around it. Each world changes **one** factor relative to the baseline, so a
change in the metrics can be traced to that factor.

| World | What changes | Expected to stress |
|---|---|---|
| `eval_textured.sdf` | Baseline: rich, non-repeating textures and static clutter | (reference) |
| `eval_low_texture.sdf` | Uniform walls and floor, four plain boxes | VO: few features |
| `eval_repetitive.sdf` | One brick pattern, checkerboard floor, identical pillars on a grid | VO: wrong matches (aliasing) |
| `eval_dynamic.sdf` | Baseline plus revolving panels and orbiting boxes in view | VO: moving outliers |
| `eval_dark.sdf` | Baseline under dim spot lights with shadows | VO: low contrast, lighting changes |
| `eval_slippery.sdf` | Baseline plus ice patches (mu = 0.1) at the corners and on a straight | Wheel odometry: slip |
| `eval_rough.sdf` | Baseline plus 6 cm humps and 3 cm speed bumps across the path | Wheel odometry and the planar assumption |

The moving objects have no collision, so they never block the robot.

Launch a world with the `world` argument (relative to `worlds/`):
```bash
ros2 launch robo_diferenciado diff_drive.launch.py world:=eval/eval_textured.sdf
```
Add `gz_args_extra:="-s --headless-rendering" rviz:=false` to run without the
Gazebo GUI, which is faster for batch runs. The cameras still render.

To make the runs repeatable, have the path follower steer with the ground
truth, so the robot drives the same real path in every world and every run:
```bash
ros2 run robo_diferenciado path_follower --ros-args -r /odom:=/gz/diff_drive/odometry
ros2 run robo_diferenciado trajectory_generator
```
Without the remap, `path_follower` steers with the wheel odometry. Its drift
then moves the real path away from the reference path, and in the slippery
world the robot can run into an obstacle. Do not pass `use_sim_time:=true` to
these two nodes: `/clock` is not bridged, so `now()` stays at 0.

### Camera noise

The stereo images get Gaussian noise, so that the visual odometry is not
evaluated on perfect images. Gazebo Fortress's own camera `<noise>` has no
effect in this setup, so the `camera_noise` node adds it instead:
`/stereo/*/image_clean` (from the bridge) goes in and `/stereo/*/image_raw`
(used by both VOs) comes out, with the header unchanged. The model is the
same as Gazebo's: independent N(0, σ) noise on every pixel channel, in
normalized intensity, then clipped. The default is σ = 0.007, about 1.8 gray
levels. Change it with `camera_noise:=<σ>`, or turn it off with
`camera_noise:=0`. The campaign script takes the same value as
`--camera-noise`.

### Running the whole comparison

`scripts/run_eval_campaign.py` runs everything for each world: it launches
the simulation without the GUI, starts the stereo VO and the ORB VO, records a
bag, drives the reference path and computes the metrics:
```bash
source install/setup.bash
python3 src/robo_diferenciado/scripts/run_eval_campaign.py                  # all 7 worlds, 1 run each
python3 src/robo_diferenciado/scripts/run_eval_campaign.py --runs 3         # 3 runs per world
python3 src/robo_diferenciado/scripts/run_eval_campaign.py --worlds dark rough --gui
```
The results go to `results/eval_<date>_<time>/`: one folder per run (bag,
trajectory plot, logs), `summary.csv` with one row per world, run and
estimator, and `summary.md` with the mean (standard deviation) of each metric.
The summary is rewritten after every run, so an interrupted campaign keeps
the runs that finished.

The worlds and textures are generated by `scripts/generate_eval_worlds.py`
with fixed seeds. To change a world, edit the script and run it again; do not
edit the `.sdf` files by hand.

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
| `--est <a> [b ...]` | One or more estimator topics (default `/odom /stereo_vo/odom`). |
| `--save-plot <file>` | Save the trajectory plot to a file. |
| `--no-show` | Do not open the plot window. |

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
