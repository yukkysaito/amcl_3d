#!/usr/bin/env python3
"""Errors of trajectories against Newer College's ground truth, as ain_slam reports them:

  newer_college_errors.py <ground_truth.csv> <name>=<poses.csv> ... [--revisits]

Each trajectory (stamp [ns], x, y, z, qx, qy, qz, qw) against the ground truth interpolated at its
stamps, within the time span common to all of them: ATE (RMSE after the best rigid alignment,
Umeyama without scale), the 1 s translation RPE (RMSE of the relative translation between poses
1 s apart) and the 10 m RPE (poses 10 m of ground truth path apart), in mm; and with --revisits
(sequence 01), the revisit error: the relative translation between the poses of the two visits of
a place (pairs of nearest ground truth positions), RMSE in mm. The body frames may differ by a rotation (estimated
from the 1 s motions).
"""
import argparse
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp

# Sequence 01's places visited twice: [s] after the ground truth's start, the two visits' windows
# (those of ain_slam's benchmark, github.com/RyuYamamoto/ain_slam)
REVISITS_01 = [((70, 80), (798, 808)), ((145, 155), (212, 222)), ((465, 475), (1206, 1216))]


def load(path):
    a = np.loadtxt(path, delimiter=',', comments='#')
    return a[:, 0].astype(np.int64), a[:, 1:4], R.from_quat(a[:, 4:8])


def umeyama(a, b):
    ma, mb = a.mean(0), b.mean(0)
    U, _, Vt = np.linalg.svd((b - mb).T @ (a - ma))
    rot = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    return rot, mb - rot @ ma


def relative(p, q, pairs):
    i, j = pairs.T
    return q[i].inv().apply(p[j] - p[i])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('truth')
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--revisits', action='store_true')
    args = ap.parse_args()
    ts, tp, tq = load(args.truth)
    unique = np.concatenate([[True], np.diff(ts) > 0])  # a few repeated stamps
    ts, tp, tq = ts[unique], tp[unique], tq[unique]
    runs = {name: load(path) for name, path in (r.split('=', 1) for r in args.runs)}
    begin = max([ts[0]] + [s[0] for s, _, _ in runs.values()])
    end = min([ts[-1]] + [s[-1] for s, _, _ in runs.values()])
    slerp = Slerp(ts * 1e-9, tq)
    regions = REVISITS_01 if args.revisits else None
    print(f'{"":14s} {"poses":>6s} {"ATE":>8s} {"RPE 1s":>8s} {"RPE 10m":>8s} {"revisit":>8s}  [mm]')
    for name, (s, p, q) in runs.items():
        m = (s >= begin) & (s <= end)
        s, p, q = s[m], p[m], q[m]
        t = s * 1e-9
        gp = np.stack([np.interp(t, ts * 1e-9, tp[:, k]) for k in range(3)], 1)
        gq = slerp(t)
        rot, trans = umeyama(p, gp)
        ate = 1e3 * np.sqrt(np.mean(np.sum((p @ rot.T + trans - gp) ** 2, axis=1)))
        rel = t - t[0]
        def pairs_after(values, step):
            j = np.searchsorted(values, values + step)
            ok = j < len(values)
            return np.column_stack([np.arange(len(values))[ok], j[ok]])
        one_s = pairs_after(rel, 1.0)
        path = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(gp, axis=0), axis=1))])
        ten_m = pairs_after(path, 10.0)
        U, _, Vt = np.linalg.svd(relative(gp, gq, one_s).T @ relative(p, q, one_s))
        body = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
        def rpe(pairs):
            e = relative(gp, gq, pairs) - relative(p, q, pairs) @ body.T
            return 1e3 * np.sqrt(np.mean(np.sum(e ** 2, axis=1)))
        row = f'{name:14s} {len(s):6d} {ate:8.1f} {rpe(one_s):8.1f} {rpe(ten_m):8.1f}'
        if regions:
            since = t - ts[0] * 1e-9
            revisit = []
            for (a0, a1), (b0, b1) in regions:
                A = np.where((since >= a0) & (since <= a1))[0]
                B = np.where((since >= b0) & (since <= b1))[0]
                for i in A:
                    if len(B):
                        revisit.append((i, B[np.argmin(np.linalg.norm(gp[B] - gp[i], axis=1))]))
            row += f' {rpe(np.array(revisit)):8.1f}' if revisit else f' {"":8s}'
        print(row + f'  (body frames {np.degrees(R.from_matrix(body).magnitude()):.1f} deg apart)')


if __name__ == '__main__':
    main()
