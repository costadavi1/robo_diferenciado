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
Run the stereo visual odometry node:
```bash
ros2 run robo_diferenciado stereo_vo_node.py --ros-args -p use_sim_time:=true
```
Run the ORB visual odometry node:
```bash
ros2 run robo_diferenciado orb_vo --ros-args -r __node:=orb_visual_odometry \
  --params-file $(ros2 pkg prefix robo_diferenciado)/share/robo_diferenciado/config/orb_vo.yaml \
  -p publish_tf:=false
```
`publish_tf:=false` keeps the ORB VO from publishing the `odom` TF, which the
diff drive controller already publishes.

Drive robot with the keyboard:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r /cmd_vel:=/diff_drive_controller/cmd_vel
```
Or let it drive the reference path by itself (instead of the keyboard). Start
the path follower first, then the trajectory generator, which sends it the path:
```bash
ros2 run robo_diferenciado path_follower --ros-args -r /odom:=/gz/diff_drive/odometry
ros2 run robo_diferenciado trajectory_generator
```
The remap makes the path follower steer with the ground truth, so the robot
drives the same real path in every world and every run. Without it,
`path_follower` steers with the wheel odometry. Its drift then moves the real
path away from the reference path, and in the slippery world the robot can run
into an obstacle. 

![Demo](media/demo.gif)

## Evaluation worlds

`worlds/eval/` holds six worlds built to compare the odometry methods. They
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

The moving objects have no collision, so they never block the robot.

Launch a world with the `world` argument (relative to `worlds/`):
```bash
ros2 launch robo_diferenciado diff_drive.launch.py world:=eval/eval_textured.sdf
```
Add `gz_args_extra:="-s --headless-rendering" rviz:=false` to run without the
Gazebo GUI, which is faster for batch runs. The cameras still render.

To make the runs repeatable, drive the reference path with the path follower
steering with the ground truth (see [Running](#running)).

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
python3 src/robo_diferenciado/scripts/run_eval_campaign.py                  # all 6 worlds, 1 run each
python3 src/robo_diferenciado/scripts/run_eval_campaign.py --runs 3         # 3 runs per world
python3 src/robo_diferenciado/scripts/run_eval_campaign.py --worlds dark slippery --gui
```
The diagram in `docs/metodologia_teste.png` summarizes the
test methodology.

The results go to `results/eval_<date>_<time>/`: one folder per run (bag,
trajectory plot, logs), `summary.csv` with one row per world, run and
estimator, and `summary.md` with the mean (standard deviation) of each metric.
The summary is rewritten after every run, so an interrupted campaign keeps
the runs that finished.


## Odometry analysis

The script `src/odom_error_analysis.py` compares the wheel odometry (`/odom`),
the stereo visual odometry (`/stereo_vo/odom`) and the ORB visual odometry
(`/orb_vo/odometry`) against the Gazebo ground truth (`/gz/diff_drive/odometry`)
using a recorded rosbag. The campaign script above uses it for every run; the
steps below are for a bag recorded by hand.

### 1. Record a bag
With the simulation, both VO nodes and the teleop running, record only the four
topics used by the script:
```bash
ros2 bag record --use-sim-time -o odom_bag /gz/diff_drive/odometry /odom /stereo_vo/odom /orb_vo/odometry
```
Drive the robot, then stop the recording with `Ctrl+C`. The `-o` folder must
not already exist, so use a new name for each recording.

### 2. Run the analysis
Source ROS 2 (the script needs `rosbag2_py` and `rclpy`) and run it from the
`src` folder:
```bash
source /opt/ros/humble/setup.bash
cd src
python3 odom_error_analysis.py ../odom_bag --bag-time --est /odom /stereo_vo/odom /orb_vo/odometry
```
Without `--est`, only `/odom` and `/stereo_vo/odom` are compared.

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

### Evaluation campaign

One run of the reference path in each evaluation world
(`run_eval_campaign.py`, camera noise σ = 0.007), driven with the ground
truth so the real path is the same in every world: 36.02 m in about 150 s.
Results from `results/eval_20261209_094835`.

![Trajectories in the evaluation worlds](media/eval_trajectories.png)

**ATE RMSE (m)**

| World | Wheels | Stereo VO | ORB VO |
|---|---|---|---|
| textured | 0.237 | **0.034** | 0.626 |
| low_texture | **0.237** | 13.763 | 6.297 |
| repetitive | **0.237** | 0.264 | 2.115 |
| dynamic | 0.237 | **0.055** | 0.835 |
| dark | 0.236 | **0.049** | 2.142 |
| slippery | 1.286 | **0.037** | 0.516 |

**Yaw RMSE (deg)**

| World | Wheels | Stereo VO | ORB VO |
|---|---|---|---|
| textured | 0.84 | **0.28** | 9.23 |
| low_texture | **0.85** | 104.75 | 118.79 |
| repetitive | **0.85** | 1.72 | 16.74 |
| dynamic | 0.85 | **0.37** | 11.24 |
| dark | 0.83 | **0.40** | 33.20 |
| slippery | 12.60 | **0.33** | 8.12 |

**Drift (final error / distance, %)**

| World | Wheels | Stereo VO | ORB VO |
|---|---|---|---|
| textured | 1.11 | **0.20** | 4.99 |
| low_texture | **1.11** | 71.52 | 26.94 |
| repetitive | **1.11** | 1.12 | 6.31 |
| dynamic | 1.11 | **0.27** | 6.43 |
| dark | 1.10 | **0.26** | 7.06 |
| slippery | 6.83 | **0.22** | 4.34 |

What the numbers show:

- **Stereo VO** is the most accurate in four of the six worlds (ATE ≤ 0.06 m)
  and close to the wheels in `repetitive`. It fails in `low_texture`: with
  almost no features it loses track and its yaw error passes 100°.
- **ORB VO** is affected by every visual factor: moving objects (`dynamic`),
  dim light (`dark`) and repeated patterns (`repetitive`). Its ATE in
  `repetitive` and `dark` is more than 3 times the `textured` value. It also
  fails in `low_texture`.
- **Wheel odometry** does not depend on the images, so it gives the same
  error (ATE 0.24 m, drift 1.1%) in the five worlds with normal floor and is
  the only method that keeps working in `low_texture`. It is the only method
  hurt by the low-friction floor of `slippery`: the wheels slip, the yaw error
  rises from 0.8° to 12.6° and the ATE is 5 times larger.
- The two kinds of odometry fail in different conditions (wheels with slip,
  visual odometry with poor texture), so they complement each other.
