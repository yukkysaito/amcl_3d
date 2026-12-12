#!/usr/bin/env python3
"""Where the ground truth of an Autoware rosbag dataset disagrees with the map, odometry, gravity.

  reference_check.py <dataset_dir> <map_dir> [--trajectory trajectory.csv] [--begin S] [--end S]
                     [--step S]

<dataset_dir> is from extract_autoware_dataset.py, <map_dir> holds Autoware's divided point cloud
map (pointcloud_map.pcd/*.pcd with pointcloud_map_metadata.yaml). The ground truth is Autoware's
EKF: where its NDT is degenerate (a tunnel) it follows the odometry and drifts, and its roll can be
off by a degree. An error that autoware_evaluation reports there may be the reference's. This
checks it at every `step` seconds (times from the first ground truth stamp), with three
independent sources:

- scans: the 10 scans from that time, placed at the ground truth pose shifted forward (+-6 m),
  and shifted to the left (+-0.6 m) and rolled (+-2 deg) together (the scans of a road trade the
  two off), scored against the map (mean of exp(-d^2 / 2 0.2^2), d the distance to the nearest
  map point, at most 1 m). The best shift is reported when it beats no shift by more than 1 %
  of the score; otherwise "-" (no shift is about as good, or the scans do not constrain it).
- odometry: the twist's speed integrated over the step (scaled by the median ratio of the
  distances over 10 s windows) minus the distance the ground truth moved. The reference jumps
  where it catches up after a drift.
- gravity: roll and pitch of the accelerometer (2 s mean, the centripetal and forward
  accelerations removed with the twist) minus the ground truth's, while driving forward
  (above 1 m/s) straight at a steady speed. The accelerometer's mounting offset is taken from
  the standstills.

A line is flagged (*) when a source disagrees by more than: 0.5 m forward, 0.15 m to the left,
0.5 deg of roll (scans), 0.4 m (odometry), 0.8 deg of roll or 0.4 deg of pitch (gravity: about
twice its noise while driving). With --trajectory (autoware_evaluation output=...), the estimate's
forward, left and roll offsets from the ground truth are printed next to them: where the scans
agree with the estimate, the error reported there is the reference's.
"""
import argparse
import glob
import os
import re

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

SIGMA = 0.2  # [m] of the score
MAX_DISTANCE = 1.0  # [m]
SCANS = 10
FORWARD = np.arange(-6.0, 6.001, 0.1)
LEFT = np.arange(-0.6, 0.601, 0.05)
ROLL = np.radians(np.arange(-2.0, 2.001, 0.25))
MIN_GAIN = 0.01  # of the score
LIMITS = {'forward': 0.5, 'left': 0.15, 'roll': 0.5, 'odometry': 0.4,
          'gravity roll': 0.8, 'gravity pitch': 0.4}


def load(dataset_dir, name):
    rows = [np.loadtxt(f, delimiter=',', ndmin=2)
            for f in sorted(glob.glob(f'{dataset_dir}/{name}_*.csv'))]
    a = np.concatenate([r for r in rows if r.size])
    a = a[np.argsort(a[:, 0], kind='stable')]
    return a[np.unique(a[:, 0], return_index=True)[1]]


def roll_pitch(q):
    """ZYX roll and pitch of quaternions (x, y, z, w) [rad]."""
    x, y, z, w = q.T
    return (np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))


def mean_filter(t, x, period, at):
    step = np.median(np.diff(t))
    k = max(1, int(round(period / step)))
    return np.interp(at, t, np.convolve(x, np.ones(k) / k, mode='same'))


class Map:
    """Tiles of the divided map, loaded on demand."""

    def __init__(self, map_dir):
        with open(f'{map_dir}/pointcloud_map_metadata.yaml') as f:
            text = f.read()
        self.size = float(re.search(r'x_resolution:\s*([\d.]+)', text).group(1))
        self.files = {(float(x), float(y)): f'{map_dir}/pointcloud_map.pcd/{name}'
                      for name, x, y in re.findall(
                          r'^(\S+\.pcd):\s*\[\s*([-\d.]+),\s*([-\d.]+)\s*\]', text, re.M)}
        self.tiles = {}

    def tile(self, key):
        if key not in self.tiles:
            self.tiles[key] = read_pcd(self.files[key]) if key in self.files else np.zeros((0, 3))
        return self.tiles[key]

    def around(self, center, radius=60.0):
        lo = np.floor((center[:2] - radius) / self.size) * self.size
        xs = np.arange(lo[0], center[0] + radius, self.size)
        ys = np.arange(lo[1], center[1] + radius, self.size)
        return np.concatenate([self.tile((x, y)) for x in xs for y in ys])


def read_pcd(path):
    """x, y, z of a binary PCD with float fields."""
    with open(path, 'rb') as f:
        fields, points = [], 0
        while True:
            line = f.readline().decode().split()
            if line[0] == 'FIELDS':
                fields = line[1:]
            elif line[0] == 'POINTS':
                points = int(line[1])
            elif line[0] == 'DATA':
                if line[1] != 'binary':
                    raise ValueError(f'{path}: DATA {line[1]} is not supported')
                break
        data = np.frombuffer(f.read(points * 4 * len(fields)), np.float32)
    return data.reshape(-1, len(fields))[:, [fields.index(c) for c in 'xyz']].astype(np.float64)


def score(tree, points):
    d, _ = tree.query(points, distance_upper_bound=MAX_DISTANCE)
    d = np.minimum(d, MAX_DISTANCE)
    return np.exp(-0.5 * (d / SIGMA) ** 2).mean()


def best_shift(scores, at_zero, values):
    """The best value, or None when it does not beat no shift by MIN_GAIN of the score."""
    best = np.unravel_index(np.argmax(scores), scores.shape)
    if scores[best] - at_zero <= MIN_GAIN * scores[best]:
        return None
    return tuple(v[i] for v, i in zip(values, best))


def check_scans(dataset_dir, world, gt, scan_stamps, start):
    forward = np.zeros(len(FORWARD))
    roll_left = np.zeros((len(ROLL), len(LEFT)))
    for stamp in scan_stamps[np.searchsorted(scan_stamps, start):][:SCANS]:
        i = min(np.searchsorted(gt[:, 0], stamp), len(gt) - 1)
        position = np.array([np.interp(stamp, gt[:, 0], gt[:, k]) for k in (1, 2, 3)])
        rotation = Rotation.from_quat(gt[i, 4:8])
        scan = np.fromfile(f'{dataset_dir}/scans/{stamp}.bin', np.float32)
        scan = scan.reshape(-1, 3).astype(np.float64)
        tree = cKDTree(world.around(position))
        heading = rotation.apply([1.0, 0.0, 0.0])
        heading[2] = 0.0
        heading /= np.linalg.norm(heading)
        points = rotation.apply(scan) + position
        forward += [score(tree, points + s * heading) for s in FORWARD]
        left = rotation.apply([0.0, 1.0, 0.0])
        for a, roll in enumerate(ROLL):
            rolled = (rotation * Rotation.from_rotvec([roll, 0.0, 0.0])).apply(scan) + position
            roll_left[a] += [score(tree, rolled + s * left) for s in LEFT]
    zero_f, zero_r, zero_l = (np.argmin(np.abs(v)) for v in (FORWARD, ROLL, LEFT))
    shift_f = best_shift(forward, forward[zero_f], (FORWARD,))
    shift_rl = best_shift(roll_left, roll_left[zero_r, zero_l], (np.degrees(ROLL), LEFT))
    return (shift_f[0] if shift_f else None,
            shift_rl[1] if shift_rl else None,
            shift_rl[0] if shift_rl else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('dataset_dir')
    parser.add_argument('map_dir')
    parser.add_argument('--trajectory', help='autoware_evaluation output=...')
    parser.add_argument('--begin', type=float, default=0.0, help='[s] from the first ground truth')
    parser.add_argument('--end', type=float, default=np.inf, help='[s]')
    parser.add_argument('--step', type=float, default=5.0, help='[s]')
    args = parser.parse_args()

    gt, twist, imu = (load(args.dataset_dir, n) for n in ('gt', 'twist', 'imu'))
    scan_stamps = np.array(sorted(int(os.path.basename(f)[:-4])
                                  for f in glob.glob(f'{args.dataset_dir}/scans/*.bin')))
    world = Map(args.map_dir)
    t0 = gt[0, 0]
    # distances: the ground truth's at 1 s (its jitter at a standstill adds up at its own rate),
    # the twist's speed integrated regardless of the direction
    knots = np.arange(gt[0, 0], gt[-1, 0], 1e9)
    path = np.stack([np.interp(knots, gt[:, 0], gt[:, k]) for k in (1, 2, 3)], axis=1)
    knot_distance = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0),
                                                                    axis=1))])
    gt_distance = np.interp(gt[:, 0], knots, knot_distance)
    speed = np.abs(twist[:, 1])
    odometry = np.concatenate([[0.0], np.cumsum(0.5 * (speed[1:] + speed[:-1]) *
                                                np.diff(twist[:, 0]) * 1e-9)])
    # median over 10 s windows of more than 20 m: robust to the reference's jumps
    edges = np.arange(gt[0, 0], gt[-1, 0], 10e9)
    moved = np.diff(np.interp(edges, gt[:, 0], gt_distance))
    driven = np.diff(np.interp(edges, twist[:, 0], odometry))
    odometry_scale = np.median(moved[driven > 20.0] / driven[driven > 20.0])

    # gravity: accelerometer roll and pitch on the ground truth stamps
    at = gt[:, 0]
    ax, ay, az, yaw_rate = (mean_filter(imu[:, 0], imu[:, c], 2.0e9, at) for c in (4, 5, 6, 3))
    speed = mean_filter(twist[:, 0], twist[:, 1], 2.0e9, at)
    acceleration = np.gradient(speed, at * 1e-9)
    gravity_roll = np.arctan2(ay - speed * yaw_rate, az)
    gravity_pitch = -np.arctan2(ax - acceleration, np.hypot(ay, az))
    gt_roll, gt_pitch = roll_pitch(gt[:, 4:8])
    still = np.abs(speed) < 0.05
    steady = (speed > 1.0) & (np.abs(yaw_rate) < 0.01) & (np.abs(acceleration) < 0.2)
    if not still.any():
        raise SystemExit('no standstill for the accelerometer offset')
    gravity_roll -= np.median((gravity_roll - gt_roll)[still])
    gravity_pitch -= np.median((gravity_pitch - gt_pitch)[still])

    estimate = None
    if args.trajectory:
        estimate = np.genfromtxt(args.trajectory, delimiter=',', names=True)

    print(f'odometry scale over the drive {odometry_scale:.4f}')
    print('    t [s] | scans: forward  left  roll | odometry | gravity: roll pitch'
          + (' | estimate: forward  left  roll' if estimate is not None else ''))
    end = min(args.end, (gt[-1, 0] - t0) * 1e-9 - args.step)
    for t in np.arange(args.begin, end, args.step):
        start, stop = t0 + t * 1e9, t0 + (t + args.step) * 1e9
        forward, left, roll = check_scans(args.dataset_dir, world, gt, scan_stamps, start)
        moved = np.interp(stop, at, gt_distance) - np.interp(start, at, gt_distance)
        driven = odometry_scale * (np.interp(stop, twist[:, 0], odometry) -
                                   np.interp(start, twist[:, 0], odometry))
        window = (at >= start) & (at < stop) & steady
        g_roll = np.degrees(np.mean((gravity_roll - gt_roll)[window])) if window.any() else None
        g_pitch = np.degrees(np.mean((gravity_pitch - gt_pitch)[window])) if window.any() else None
        # every value is where that source puts the pose relative to the ground truth (the sign
        # of the estimate's error): e.g. a positive forward shift means the reference is behind
        values = {'forward': forward, 'left': left, 'roll': roll, 'odometry': driven - moved,
                  'gravity roll': g_roll, 'gravity pitch': g_pitch}
        flagged = any(v is not None and abs(v) > LIMITS[k] for k, v in values.items())

        def show(v, width, digits):
            return f'{v:+{width}.{digits}f}' if v is not None else f'{"-":>{width}}'

        line = (f'{"*" if flagged else " "} {t:7.1f} | {show(forward, 14, 1)} {show(left, 5, 2)} '
                f'{show(roll, 5, 1)} | {show(driven - moved, 8, 2)} | '
                f'{show(g_roll, 13, 2)} {show(g_pitch, 5, 2)}')
        if estimate is not None:
            rows = (estimate['stamp'] >= start) & (estimate['stamp'] < stop)
            if rows.any():
                line += (f' | {np.mean(estimate["lon"][rows]):+16.2f} '
                         f'{np.mean(estimate["lat"][rows]):+5.2f} '
                         f'{np.degrees(np.mean(estimate["roll"][rows])):+5.2f}')
        print(line, flush=True)


if __name__ == '__main__':
    main()
