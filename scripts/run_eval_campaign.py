#!/usr/bin/env python3
"""Run the odometry comparison in every evaluation world and collect the metrics.

For each world and each repetition:
  1. launch the simulation (headless by default) with the chosen world
  2. start the stereo VO and the ORB VO
  3. record a bag with the ground truth and the estimator topics
  4. drive the reference path (path_follower steers with the ground truth,
     so the real path is the same in every world)
  5. stop everything and compute the metrics with odom_error_analysis.py

Output (in --out, default <workspace>/results/eval_<date>_<time>/):
  <world>_run<k>/bag/              rosbag2 (sqlite3)
  <world>_run<k>/trajectories.png  aligned trajectories
  <world>_run<k>/logs/             stdout/stderr of every process
  summary.csv                      one row per world x run x estimator
  summary.md                       mean (std) per world x estimator

Usage (after sourcing the workspace):
  python3 src/robo_diferenciado/scripts/run_eval_campaign.py
  python3 src/robo_diferenciado/scripts/run_eval_campaign.py --worlds textured dark --runs 3
  python3 src/robo_diferenciado/scripts/run_eval_campaign.py --gui
"""
import argparse
import csv
import datetime
import math
import os
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
from odom_error_analysis import evaluate, plot_trajectories, read_bag  # noqa: E402

PKG = 'robo_diferenciado'
ALL_WORLDS = ['textured', 'low_texture', 'repetitive', 'dynamic', 'dark', 'slippery', 'rough']
GT = '/gz/diff_drive/odometry'
ESTIMATORS = {'/odom': 'wheels', '/stereo_vo/odom': 'stereo VO', '/orb_vo/odometry': 'ORB VO'}
METRICS = [('ate_rmse_m', 'ATE RMSE (m)', 3), ('yaw_rmse_deg', 'yaw RMSE (deg)', 2),
           ('final_err_m', 'final error (m)', 3), ('drift_pct', 'drift (%)', 2)]


# Every process of the campaign runs in its own ROS domain and Gazebo partition,
# so leftover processes from other runs cannot publish into it (and vice versa).
ISOLATED_ENV = dict(os.environ)
ISOLATED_ENV['ROS_DOMAIN_ID'] = str(10 + os.getpid() % 90)
ISOLATED_ENV['IGN_PARTITION'] = f'odom_eval_{os.getpid()}'

# Processes that must not be running when a campaign starts.
CONFLICTING = r'ign gazebo|parameter_bridge|robot_state_publisher|lib/robo_diferenciado/'


class Proc:
    """A process started in its own session, so the whole tree can be stopped."""

    def __init__(self, name, cmd, log_dir):
        self.name = name
        self.log = open(os.path.join(log_dir, f'{name}.log'), 'w')
        self.p = subprocess.Popen(cmd, stdout=self.log, stderr=subprocess.STDOUT, env=ISOLATED_ENV,
                                  start_new_session=True)

    def running(self):
        return self.p.poll() is None

    def stop(self, sig_timeout=15.0):
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            if not self.running():
                break
            try:
                os.killpg(self.p.pid, sig)
            except ProcessLookupError:
                break
            try:
                self.p.wait(timeout=sig_timeout)
            except subprocess.TimeoutExpired:
                continue
        # Remaining children (e.g. gazebo started by ros2 launch) share the group.
        try:
            os.killpg(self.p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        self.log.close()


def wait_for_topic(topic, timeout):
    """True once one message arrives on topic, False on timeout.

    `ros2 topic echo` exits at once while the topic does not exist yet, so retry.
    """
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            r = subprocess.run(['ros2', 'topic', 'echo', '--once', '--no-arr', topic], env=ISOLATED_ENV,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                               timeout=max(1.0, deadline - time.time()))
            if r.returncode == 0:
                return True
        except subprocess.TimeoutExpired:
            return False
        time.sleep(1.0)
    return False


def log(msg):
    print(f'[{datetime.datetime.now():%H:%M:%S}] {msg}', flush=True)


def run_once(world, run_dir, args):
    log_dir = os.path.join(run_dir, 'logs')
    os.makedirs(log_dir, exist_ok=True)
    share = get_package_share_directory(PKG)
    procs = []

    def start(name, cmd):
        procs.append(Proc(name, cmd, log_dir))
        return procs[-1]

    try:
        launch = ['ros2', 'launch', PKG, 'diff_drive.launch.py',
                  f'world:=eval/eval_{world}.sdf', f'rviz:={str(args.gui).lower()}',
                  f'camera_noise:={args.camera_noise}']
        if not args.gui:
            launch.append('gz_args_extra:=-s --headless-rendering')
        start('sim', launch)
        log('  waiting for the simulation (/odom)...')
        if not wait_for_topic('/odom', args.startup_timeout):
            raise RuntimeError('simulation did not start (no /odom); see logs/sim.log')

        start('stereo_vo', ['ros2', 'run', PKG, 'stereo_vo_node.py', '--ros-args',
                            '-p', 'use_sim_time:=true', '-p', 'publish_debug_image:=false'])
        start('orb_vo', ['ros2', 'run', PKG, 'orb_vo', '--ros-args',
                         '-r', '__node:=orb_visual_odometry',
                         '--params-file', os.path.join(share, 'config', 'orb_vo.yaml'),
                         '-p', 'publish_debug_image:=false', '-p', 'publish_tf:=false'])
        for topic in ('/stereo_vo/odom', '/orb_vo/odometry'):
            if not wait_for_topic(topic, args.startup_timeout):
                log(f'  WARNING: no message on {topic} yet; recording anyway')

        bag_dir = os.path.join(run_dir, 'bag')
        bag = start('bag', ['ros2', 'bag', 'record', '-o', bag_dir, GT, *ESTIMATORS])
        time.sleep(3.0)

        start('path_follower', ['ros2', 'run', PKG, 'path_follower', '--ros-args',
                                '-r', f'/odom:={GT}'])
        time.sleep(1.0)
        gen = start('trajectory_generator', ['ros2', 'run', PKG, 'trajectory_generator'])
        log('  driving the reference path...')
        t0 = time.time()
        while gen.running() and time.time() - t0 < args.run_timeout:
            if not procs[0].running():
                raise RuntimeError('simulation died; see logs/sim.log')
            time.sleep(1.0)
        if gen.running():
            log(f'  WARNING: path not finished after {args.run_timeout:.0f} s; stopping')
        else:
            log(f'  path finished in {time.time() - t0:.0f} s')
        time.sleep(2.0)
        bag.stop()
    finally:
        previous = signal.signal(signal.SIGINT, signal.SIG_IGN)  # a 2nd Ctrl+C must not
        try:                                                     # leave orphans behind
            for p in reversed(procs):
                p.stop()
        finally:
            signal.signal(signal.SIGINT, previous)
        time.sleep(3.0)

    _, dist, results, curves = evaluate(bag_dir, GT, list(ESTIMATORS), bag_time=True)
    gt = read_bag(bag_dir, [GT], 'sqlite3', True)[GT]
    plot_trajectories(gt, {ESTIMATORS[k]: v for k, v in curves.items()},
                      f'{world} - {os.path.basename(run_dir)}',
                      os.path.join(run_dir, 'trajectories.png'), show=False)
    return dist, results


def fmt_cell(values, digits):
    v = [x for x in values if not math.isnan(x)]
    if not v:
        return 'failed'
    mean = sum(v) / len(v)
    cell = f'{mean:.{digits}f}'
    if len(v) > 1:
        std = math.sqrt(sum((x - mean) ** 2 for x in v) / (len(v) - 1))
        cell += f' ({std:.{digits}f})'
    if len(v) < len(values):
        cell += f' [{len(v)}/{len(values)} ok]'
    return cell


def write_summary(rows, out):
    with open(os.path.join(out, 'summary.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    lines = ['# Odometry comparison', '',
             'Values are the mean over runs; the sample standard deviation is in '
             'parentheses. "failed" means the estimator published no usable data.', '']
    worlds = list(dict.fromkeys(r['world'] for r in rows))
    for key, title, digits in METRICS:
        lines += [f'## {title}', '',
                  '| world | ' + ' | '.join(ESTIMATORS.values()) + ' |',
                  '|---|' + '---|' * len(ESTIMATORS)]
        for wname in worlds:
            cells = [fmt_cell([r[key] for r in rows
                               if r['world'] == wname and r['estimator'] == e], digits)
                     for e in ESTIMATORS.values()]
            lines.append(f'| {wname} | ' + ' | '.join(cells) + ' |')
        lines.append('')
    dists = {wname: [r['gt_dist_m'] for r in rows if r['world'] == wname] for wname in worlds}
    lines += ['## Distance traveled (ground truth)', '']
    lines += [f'- {wname}: {fmt_cell(d, 2)} m' for wname, d in dists.items()]
    with open(os.path.join(out, 'summary.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return '\n'.join(lines)


def conflicting_processes():
    r = subprocess.run(['pgrep', '-af', CONFLICTING], capture_output=True, text=True)
    me = str(os.getpid())
    return [line for line in r.stdout.splitlines()
            if line and line.split()[0] != me and 'pgrep' not in line]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--worlds', nargs='+', default=ALL_WORLDS, choices=ALL_WORLDS)
    ap.add_argument('--runs', type=int, default=1, help='repetitions per world')
    ap.add_argument('--out', help='output folder (default: results/eval_<date>_<time>)')
    ap.add_argument('--gui', action='store_true', help='show Gazebo and RViz')
    ap.add_argument('--ignore-running', action='store_true',
                    help='start even if other simulation processes are running')
    ap.add_argument('--camera-noise', type=float, default=0.007,
                    help='std. dev. of the Gaussian camera noise (0 disables it)')
    ap.add_argument('--startup-timeout', type=float, default=90.0)
    ap.add_argument('--run-timeout', type=float, default=600.0,
                    help='max wall time to drive the path (s)')
    args = ap.parse_args()

    running = conflicting_processes()
    if running and not args.ignore_running:
        print('These simulation processes are already running (left over from an '
              'interrupted run?):\n  ' + '\n  '.join(l[:150] for l in running) +
              '\nStop them first (kill <pid>), or pass --ignore-running. The campaign is '
              'isolated from them, but they still compete for CPU/GPU.')
        sys.exit(1)

    ws_root = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
    out = args.out or os.path.join(ws_root, 'results',
                                   f'eval_{datetime.datetime.now():%Y%m%d_%H%M%S}')
    os.makedirs(out, exist_ok=True)
    log(f'output: {out}  (ROS_DOMAIN_ID={ISOLATED_ENV["ROS_DOMAIN_ID"]}, '
        f'IGN_PARTITION={ISOLATED_ENV["IGN_PARTITION"]})')

    rows = []
    for world in args.worlds:
        for k in range(1, args.runs + 1):
            name = f'{world}_run{k}'
            log(f'{name}')
            run_dir = os.path.join(out, name)
            try:
                dist, results = run_once(world, run_dir, args)
            except Exception as e:  # keep the campaign going
                log(f'  ERROR: {e}')
                continue
            for r in results:
                rows.append(dict(world=world, run=k, estimator=ESTIMATORS[r['estimator']],
                                 topic=r['estimator'], gt_dist_m=dist, n_msgs=r['n_msgs'],
                                 **{m: r[m] for m, _, _ in METRICS}))
                log(f'  {ESTIMATORS[r["estimator"]]:<10} ATE {r["ate_rmse_m"]:.3f} m'
                    f' | drift {r["drift_pct"]:.2f} %')
            write_summary(rows, out)  # partial results survive an interrupted campaign

    if not rows:
        sys.exit('No run finished.')
    print('\n' + write_summary(rows, out))
    log(f'done: {out}')


if __name__ == '__main__':
    main()
