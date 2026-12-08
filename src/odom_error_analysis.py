#!/usr/bin/env python3
"""
Compares one or more odometries against the ground truth from a ROS 2 bag.

Usage:
    python3 odom_error_analysis.py test1
    python3 odom_error_analysis.py test1 --storage mcap
"""
import argparse

import numpy as np
import matplotlib.pyplot as plt
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def read_bag(path, topics, storage, use_bag_time=False):
    """Returns {topic: Nx4 array with (t, x, y, yaw)}."""
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id=storage),
                ConverterOptions('', ''))
    data = {t: [] for t in topics}
    while reader.has_next():
        topic, raw, bag_ns = reader.read_next()
        if topic not in data:
            continue
        m = deserialize_message(raw, Odometry)
        if use_bag_time:
            t = bag_ns * 1e-9  # recording time, same clock for all topics
        else:
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y ** 2 + q.z ** 2))
        data[topic].append((t, p.x, p.y, yaw))
    return {k: np.array(v) for k, v in data.items()}


def interpolate(gt, t):
    """Interpolates the GT at times t -> Nx3 (x, y, yaw)."""
    x = np.interp(t, gt[:, 0], gt[:, 1])
    y = np.interp(t, gt[:, 0], gt[:, 2])
    yaw = wrap(np.interp(t, gt[:, 0], np.unwrap(gt[:, 3])))
    return np.column_stack([x, y, yaw])


def align_first_pose(est, gt):
    """Moves/rotates the estimate so its 1st pose matches the GT's 1st pose."""
    ang = gt[0, 2] - est[0, 2]
    c, s = np.cos(ang), np.sin(ang)
    R = np.array([[c, -s], [s, c]])
    xy = (R @ (est[:, :2] - est[0, :2]).T).T + gt[0, :2]
    return np.column_stack([xy, wrap(est[:, 2] + ang)])


def rmse(v):
    return float(np.sqrt(np.mean(np.square(v))))


def evaluate(bag, gt_topic, est_topics, storage='sqlite3', bag_time=False):
    """Computes the metrics of each estimator against the GT.

    Returns (data, total_dist, results, curves):
      data        {topic: Nx4 (t, x, y, yaw)} as read from the bag
      total_dist  distance traveled according to the GT (m)
      results     list of dicts with keys estimator, n_msgs, ate_rmse_m,
                  yaw_rmse_deg, final_err_m, drift_pct (NaN when no data)
      curves      {topic: Mx3 (x, y, yaw) aligned estimate} for plotting
    """
    data = read_bag(bag, [gt_topic] + list(est_topics), storage, bag_time)
    gt = data[gt_topic]
    if len(gt) < 2:
        raise RuntimeError(f'No ground truth messages in {gt_topic}')
    total_dist = float(np.sum(np.linalg.norm(np.diff(gt[:, 1:3], axis=0), axis=1)))

    results, curves = [], {}
    nan = float('nan')
    for name in est_topics:
        e = data[name]
        row = dict(estimator=name, n_msgs=len(e), ate_rmse_m=nan,
                   yaw_rmse_deg=nan, final_err_m=nan, drift_pct=nan)
        if len(e):
            e = e[(e[:, 0] >= gt[0, 0]) & (e[:, 0] <= gt[-1, 0])]  # only where GT exists
        if len(e) >= 2:
            gt_i = interpolate(gt, e[:, 0])
            aligned = align_first_pose(e[:, 1:], gt_i)
            pos_err = np.linalg.norm(aligned[:, :2] - gt_i[:, :2], axis=1)
            yaw_err = wrap(aligned[:, 2] - gt_i[:, 2])
            row.update(ate_rmse_m=rmse(pos_err),
                       yaw_rmse_deg=float(np.degrees(rmse(yaw_err))),
                       final_err_m=float(pos_err[-1]),
                       drift_pct=float(100 * pos_err[-1] / max(total_dist, 1e-9)))
            curves[name] = aligned
        results.append(row)
    return data, total_dist, results, curves


def plot_trajectories(gt, curves, title, save_path=None, show=True):
    if not show:
        plt.switch_backend('Agg')
    fig = plt.figure(figsize=(7, 7))
    plt.plot(gt[:, 1], gt[:, 2], 'k-', lw=2, label='ground truth')
    for name, aligned in curves.items():
        plt.plot(aligned[:, 0], aligned[:, 1], label=name)
    plt.axis('equal')
    plt.grid(True)
    plt.xlabel('x (m)')
    plt.ylabel('y (m)')
    plt.legend()
    plt.title(title)
    if save_path:
        fig.savefig(save_path, dpi=150, bbox_inches='tight')
    if show:
        plt.show()
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--storage', default='sqlite3', help='sqlite3 or mcap')
    ap.add_argument('--gt', default='/gz/diff_drive/odometry')
    ap.add_argument('--est', nargs='+', default=['/odom', '/stereo_vo/odom'],
                    help='one or more estimator topics')
    ap.add_argument('--bag-time', action='store_true',
                    help='use bag recording time instead of header.stamp')
    ap.add_argument('--save-plot', help='save the trajectory plot to this file')
    ap.add_argument('--no-show', action='store_true', help='do not open the plot window')
    args = ap.parse_args()

    data, total_dist, results, curves = evaluate(
        args.bag, args.gt, args.est, args.storage, args.bag_time)
    for name, d in data.items():
        if len(d) == 0:
            print(f'{name:<25}      0 msgs')
        else:
            print(f'{name:<25} {len(d):>6} msgs | t = [{d[0, 0]:.3f}, {d[-1, 0]:.3f}]')
    for r in results:
        if r['n_msgs'] and np.isnan(r['ate_rmse_m']):
            print(f'WARNING: {r["estimator"]} does not overlap in time with the GT. '
                  'Compare the time ranges above (try --bag-time).')

    print(f'\nDistance traveled (GT): {total_dist:.2f} m\n')
    print(f'{"estimator":<20}{"ATE RMSE (m)":>14}{"yaw RMSE (deg)":>16}'
          f'{"final error (m)":>17}{"drift (%)":>11}')
    for r in results:
        print(f'{r["estimator"]:<20}{r["ate_rmse_m"]:>14.3f}{r["yaw_rmse_deg"]:>16.2f}'
              f'{r["final_err_m"]:>17.3f}{r["drift_pct"]:>11.2f}')

    plot_trajectories(data[args.gt], curves, 'Trajectories (aligned at the 1st pose)',
                      args.save_plot, show=not args.no_show)


if __name__ == '__main__':
    main()
