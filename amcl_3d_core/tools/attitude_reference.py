#!/usr/bin/env python3
"""Roll and pitch of a trajectory against a gyro-based reference (Autoware rosbag dataset).

  attitude_reference.py <dataset_dir> <trajectory.csv> [--crossover SECONDS]

<dataset_dir> is from extract_autoware_dataset.py, <trajectory.csv> from autoware_evaluation
(output=...). An EKF's roll and pitch lag the vibrations of the body on its suspension, so the
dataset's ground truth cannot measure them. The reference takes the slow part (periods above
`crossover`) of the ground truth roll and pitch and the fast part of the integrated IMU roll and
pitch rates, both with zero-phase Gaussian filters (small angles: Euler rates ~ body rates).

Reports per estimate (the trajectory, Autoware's NDT and EKF poses of the dataset): the RMS of its
roll and pitch error (bias removed) and of the error's fast part (periods below 2 s), next to the
RMS of the fast motion itself.
"""
import argparse
import glob

import numpy as np

STEP = 0.005  # [s] grid of the reference (the IMU rate)


def load(dataset_dir, name):
    rows = [np.loadtxt(f, delimiter=',', ndmin=2)
            for f in sorted(glob.glob(f'{dataset_dir}/{name}_*.csv'))]
    a = np.concatenate([r for r in rows if r.size])
    a = a[np.argsort(a[:, 0], kind='stable')]
    a = a[np.unique(a[:, 0], return_index=True)[1]]
    a[:, 0] *= 1e-9
    return a


def roll_pitch(q):
    """ZYX roll and pitch of quaternions (x, y, z, w) [rad]."""
    x, y, z, w = q.T
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    return roll, pitch


def lowpass(x, period, step):
    """Zero-phase Gaussian low-pass passing periods above about `period`."""
    sigma = period / np.pi
    k = np.arange(-int(4 * sigma / step), int(4 * sigma / step) + 1) * step
    w = np.exp(-0.5 * (k / sigma) ** 2)
    return np.convolve(np.pad(x, len(k) // 2, mode='edge'), w / w.sum(), mode='valid')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('dataset_dir')
    parser.add_argument('trajectory')
    parser.add_argument('--crossover', type=float, default=3.0, help='[s]')
    args = parser.parse_args()

    imu, gt, ndt = (load(args.dataset_dir, n) for n in ('imu', 'gt', 'ndt'))
    t = np.arange(gt[0, 0], gt[-1, 0], STEP)
    gt_roll, gt_pitch = roll_pitch(gt[:, 4:8])
    reference = []
    for angle, rate in ((gt_roll, imu[:, 1]), (gt_pitch, imu[:, 2])):
        slow = lowpass(np.interp(t, gt[:, 0], angle), args.crossover, STEP)
        integrated = np.cumsum(np.interp(t, imu[:, 0], rate)) * STEP
        reference.append(slow + integrated - lowpass(integrated, args.crossover, STEP))
    print(f'fast motion (periods below 2 s): roll '
          f'{np.degrees(np.std(reference[0] - lowpass(reference[0], 2.0, STEP))):.3f} deg, pitch '
          f'{np.degrees(np.std(reference[1] - lowpass(reference[1], 2.0, STEP))):.3f} deg')

    trajectory = np.genfromtxt(args.trajectory, delimiter=',', names=True)
    stamps = trajectory['stamp'] * 1e-9
    begin, end = stamps[0] + 5.0, stamps[-1]  # the evaluation's warm-up
    estimates = {'trajectory': (stamps, np.stack(
        [trajectory[f'est_q{c}'] for c in 'xyzw'], axis=1))}
    for name, rows in (('autoware ndt', ndt), ('autoware ekf', gt)):
        estimates[name] = (rows[:, 0], rows[:, 4:8])
    for name, (times, quaternions) in estimates.items():
        keep = (times >= begin) & (times <= end)
        times = times[keep]
        step = np.median(np.diff(times))
        report = []
        for angle, ref in zip(roll_pitch(quaternions[keep]), reference):
            error = np.degrees(angle - np.interp(times, t, ref))
            fast = error - lowpass(error, 2.0, step)
            report.append(f'{np.std(error):.3f} (fast {np.sqrt(np.mean(fast ** 2)):.3f})')
        print(f'{name:13s} roll {report[0]} pitch {report[1]} deg')


if __name__ == '__main__':
    main()
