#!/usr/bin/env python3
"""Newer College (2020, Ouster OS1-64) raw format to a dataset for newer_college_mapping:

  extract_newer_college.py <sequence_dir> <dataset_dir> [--voxel 0.1]

<sequence_dir>: raw_format/ouster_zip_files/*.zip and raw_format/ouster_imu/data.csv, or
rosbag/*.bag (/os1_cloud_node/points and /imu; needs the rosbags package), and
ground_truth/registered_poses.csv. Writes <dataset_dir>/scans/<stamp_ns>.bin (float32 x, y, z,
the point's time after the stamp [s]; the LiDAR frame; one point per voxel, the first; the points
within 1 m of the sensor, the person carrying it, left out), imu.csv (stamp_ns, gyro xyz,
accelerometer xyz; the IMU frame) and ground_truth.csv (stamp_ns, x, y, z, qx, qy, qz, qw: the
LiDAR's pose; the ground truth is the base frame's, and the LiDAR frame is 113.4 mm above it,
turned by 135 deg about z: the OS1 mounted at -45 deg (frontier_description), its LiDAR frame
turned by 180 deg and 36.18 mm above its sensor frame).
"""
import argparse, glob, os, zipfile
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from scipy.spatial.transform import Rotation

FIELDS = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('i', '<f4'), ('t', '<u4'),
                   ('refl', '<u2'), ('ring', 'u1'), ('noise', '<u2'), ('range', '<u4')])


def convert(zip_path, out, voxel):
    n = 0
    with zipfile.ZipFile(zip_path) as z:
        for name in z.namelist():
            if not name.endswith('.pcd') or '(' in name:  # a few duplicates, 'name(1).pcd'
                continue
            sec, nsec = os.path.basename(name)[6:-4].split('_')
            stamp = int(sec) * 10**9 + int(nsec)
            data = z.read(name)
            start = data.index(b'DATA binary\n') + len(b'DATA binary\n')
            a = np.frombuffer(data, FIELDS, offset=start, count=(len(data) - start) // FIELDS.itemsize)
            write_scan(out, stamp, a, voxel)
            n += 1
    return n


def write_scan(out, stamp, a, voxel):
    xyz = np.stack([a['x'], a['y'], a['z']], 1)
    keep = (a['range'] > 0) & np.isfinite(xyz).all(1) & ~(np.abs(xyz) < 1.0).all(1)
    xyz, t = xyz[keep], a['t'][keep]
    _, first = np.unique(np.floor(xyz / voxel).astype(np.int32), axis=0, return_index=True)
    first.sort()
    rows = np.column_stack([xyz[first], t[first].astype(np.float64) * 1e-9]).astype(np.float32)
    rows.tofile(os.path.join(out, f'{stamp}.bin'))


def from_rosbag(bags, scans, voxel):
    """The scans and the IMU samples of the rosbags (ROS 1)."""
    from rosbags.highlevel import AnyReader
    from pathlib import Path
    imu = []
    n = 0
    with AnyReader([Path(b) for b in bags]) as reader:
        connections = [c for c in reader.connections
                       if c.topic in ('/os1_cloud_node/points', '/os1_cloud_node/imu')]
        for connection, _, raw in reader.messages(connections=connections):
            msg = reader.deserialize(raw, connection.msgtype)
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if connection.topic.endswith('imu'):
                w, f = msg.angular_velocity, msg.linear_acceleration
                imu.append([stamp, w.x, w.y, w.z, f.x, f.y, f.z])
                continue
            offsets = {f.name: f.offset for f in msg.fields}
            names = ['x', 'y', 'z', 't', 'range']
            dtype = np.dtype({'names': names, 'formats': [FIELDS.fields[k][0] for k in names],
                              'offsets': [offsets[k] for k in names], 'itemsize': msg.point_step})
            write_scan(scans, stamp, np.frombuffer(bytes(msg.data), dtype), voxel)
            n += 1
    return n, np.array(imu)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('sequence')
    p.add_argument('dataset')
    p.add_argument('--voxel', type=float, default=0.1)
    p.add_argument('--ground-truth-only', action='store_true')
    args = p.parse_args()
    scans = os.path.join(args.dataset, 'scans')
    os.makedirs(scans, exist_ok=True)
    bags = sorted(glob.glob(os.path.join(args.sequence, 'rosbag/*.bag')))
    zips = sorted(glob.glob(os.path.join(args.sequence, 'raw_format/ouster_zip_files/*.zip')))
    if args.ground_truth_only:
        total = 0
    elif zips:
        with ProcessPoolExecutor(8) as pool:
            total = sum(pool.map(convert, zips, [scans] * len(zips), [args.voxel] * len(zips)))
        raw = np.loadtxt(os.path.join(args.sequence, 'raw_format/ouster_imu/data.csv'),
                         delimiter=',', comments='#')
        imu = np.column_stack([raw[:, 1] * 10**9 + raw[:, 2], raw[:, 3:9]])
    else:
        total, imu = from_rosbag(bags, scans, args.voxel)
    if not args.ground_truth_only:
        with open(os.path.join(args.dataset, 'imu.csv'), 'w') as f:
            for r in imu:
                f.write('%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n' % (int(r[0]), *r[1:7]))
    gt = np.loadtxt(os.path.join(args.sequence, 'ground_truth/registered_poses.csv'), delimiter=',',
                    comments='#')
    base = Rotation.from_quat(gt[:, 5:9])
    lidar_in_base = Rotation.from_euler('z', 135, degrees=True)
    position = gt[:, 2:5] + base.apply([0.0, 0.0, 0.077258 + 0.03618])
    orientation = (base * lidar_in_base).as_quat()
    with open(os.path.join(args.dataset, 'ground_truth.csv'), 'w') as f:
        for r, p, q in zip(gt, position, orientation):
            f.write('%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n' % (int(r[0]) * 10**9 + int(r[1]), *p, *q))
    print(f'{total} scans, {len(gt)} ground truth poses')


if __name__ == '__main__':
    main()
