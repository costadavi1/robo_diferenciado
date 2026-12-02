#!/usr/bin/env python3
"""
Compares 2 odometries against the ground truth from a ROS 2 bag.

Usage:
    python3 compare_simple.py test1
    python3 compare_simple.py test1 --storage mcap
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--storage', default='sqlite3', help='sqlite3 or mcap')
    ap.add_argument('--gt', default='/gz/diff_drive/odometry')
    ap.add_argument('--est', nargs=2, default=['/odom', '/stereo_vo/odom'])
    ap.add_argument('--bag-time', action='store_true',
                    help='use bag recording time instead of header.stamp')
    args = ap.parse_args()

    data = read_bag(args.bag, [args.gt] + args.est, args.storage, args.bag_time)
    for name, d in data.items():
        if len(d) == 0:
            raise SystemExit(f'No messages in {name}')
        print(f'{name:<25} {len(d):>6} msgs | t = [{d[0, 0]:.3f}, {d[-1, 0]:.3f}]')

    gt = data[args.gt]
    total_dist = np.sum(np.linalg.norm(np.diff(gt[:, 1:3], axis=0), axis=1))

    plt.figure(figsize=(7, 7))
    plt.plot(gt[:, 1], gt[:, 2], 'k-', lw=2, label='ground truth')

    results = []
    for name in args.est:
        e = data[name]
        e = e[(e[:, 0] >= gt[0, 0]) & (e[:, 0] <= gt[-1, 0])]  # only where GT exists
        if len(e) < 2:
            raise SystemExit(f'{name} does not overlap in time with the GT. '
                             'Compare the time ranges above (try --bag-time).')
        gt_i = interpolate(gt, e[:, 0])
        aligned = align_first_pose(e[:, 1:], gt_i)

        pos_err = np.linalg.norm(aligned[:, :2] - gt_i[:, :2], axis=1)
        yaw_err = wrap(aligned[:, 2] - gt_i[:, 2])

        results.append((name,
                        rmse(pos_err),                      # ATE RMSE (m)
                        np.degrees(rmse(yaw_err)),          # yaw RMSE (deg)
                        pos_err[-1],                        # final error (m)
                        100 * pos_err[-1] / total_dist))    # drift (%)
        plt.plot(aligned[:, 0], aligned[:, 1], label=name)

    print(f'\nDistance traveled (GT): {total_dist:.2f} m\n')
    print(f'{"estimator":<20}{"ATE RMSE (m)":>14}{"yaw RMSE (deg)":>16}'
          f'{"final error (m)":>17}{"drift (%)":>11}')
    for name, ate, yaw, final, drift in results:
        print(f'{name:<20}{ate:>14.3f}{yaw:>16.2f}{final:>17.3f}{drift:>11.2f}')

    plt.axis('equal')
    plt.grid(True)
    plt.xlabel('x (m)')
    plt.ylabel('y (m)')
    plt.legend()
    plt.title('Trajectories (aligned at the 1st pose)')
    plt.show()


if __name__ == '__main__':
    main()
    