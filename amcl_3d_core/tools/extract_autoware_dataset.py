#!/usr/bin/env python3
"""Extracts the localization inputs of an Autoware rosbag (mcap) for autoware_evaluation.

  extract_autoware_dataset.py <rosbag_dir> <dataset_dir> [--jobs N] [--tables a,b,...]
                              [--navsat-topic TOPIC]

Needs a ROS 2 environment with the Autoware message packages (source its setup.bash). Each mcap
file of <rosbag_dir> is read by its own process. Writes into <dataset_dir>:

  scans/<stamp_ns>.bin   /localization/util/downsample/pointcloud (the input of Autoware's NDT),
                         float32 x, y, z in its frame (base_link); empty if the bag has none (the
                         evaluations then take the dense scans: scans=dense)
  gt_<chunk>.csv         /localization/kinematic_state: stamp, x, y, z, qx, qy, qz, qw
  ndt_<chunk>.csv        /localization/pose_estimator/pose_with_covariance: the same, then the
                         x, y, yaw variances
  twist_<chunk>.csv      /localization/twist_estimator/twist_with_covariance: stamp, vx, vy, vz,
                         wx, wy, wz
  velocity_<chunk>.csv   /vehicle/status/velocity_status: stamp, longitudinal velocity, heading rate
  imu_<chunk>.csv        /sensing/imu/imu_data: stamp, wx, wy, wz, ax, ay, az
  gnss_<chunk>.csv       /sensing/gnss/pose_with_covariance: stamp, x, y, z, qx, qy, qz, qw, then
                         the 36 values of the covariance
  navsat_<chunk>.csv     the receiver's fixes (--navsat-topic; by default the NavSatFix topic
                         under /sensing/gnss): stamp, latitude, longitude [deg], altitude [m]
                         (ellipsoidal), for a geoid model's height where the GNSS measured

--tables extracts only those (e.g. navsat: to add it to a dataset; scans is a table too).

Stamps are header stamps in nanoseconds; <chunk> is the index of the mcap file.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import glob
import os

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

TOPICS = {
    '/localization/util/downsample/pointcloud': 'scans',
    '/localization/kinematic_state': 'gt',
    '/localization/pose_estimator/pose_with_covariance': 'ndt',
    '/localization/twist_estimator/twist_with_covariance': 'twist',
    '/vehicle/status/velocity_status': 'velocity',
    '/sensing/imu/imu_data': 'imu',
    '/sensing/gnss/pose_with_covariance': 'gnss',
}
TABLES = ('gt', 'ndt', 'twist', 'velocity', 'imu', 'gnss', 'navsat')


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def pose_row(stamp, pose):
    p, q = pose.position, pose.orientation
    return (stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w)


def row_of(name, msg):
    if name == 'gt':
        return pose_row(stamp_ns(msg.header.stamp), msg.pose.pose)
    if name == 'ndt':
        c = msg.pose.covariance
        return pose_row(stamp_ns(msg.header.stamp), msg.pose.pose) + (c[0], c[7], c[35])
    if name == 'gnss':
        return pose_row(stamp_ns(msg.header.stamp), msg.pose.pose) + tuple(msg.pose.covariance)
    if name == 'twist':
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        return (stamp_ns(msg.header.stamp), v.x, v.y, v.z, w.x, w.y, w.z)
    if name == 'velocity':
        return (stamp_ns(msg.header.stamp), msg.longitudinal_velocity, msg.heading_rate)
    if name == 'navsat':
        return (stamp_ns(msg.header.stamp), msg.latitude, msg.longitude, msg.altitude)
    w, a = msg.angular_velocity, msg.linear_acceleration  # imu
    return (stamp_ns(msg.header.stamp), w.x, w.y, w.z, a.x, a.y, a.z)


def navsat_topic(types):
    """The NavSatFix topic under /sensing/gnss (the first by name), if any."""
    found = sorted(t for t, kind in types.items()
                   if kind == 'sensor_msgs/msg/NavSatFix' and t.startswith('/sensing/gnss/'))
    return found[0] if found else None


def extract(mcap, out_dir, chunk, tables, navsat):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=mcap, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topics = dict(TOPICS)
    navsat = navsat or navsat_topic(types)
    if navsat:
        topics[navsat] = 'navsat'
    topics = {t: name for t, name in topics.items() if name in tables and t in types}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    rows = {name: [] for name in TABLES if name in tables}
    scans = 0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        name = topics[topic]
        msg = deserialize_message(data, get_message(types[topic]))
        if name == 'scans':
            points = point_cloud2.read_points(msg, field_names=['x', 'y', 'z'], skip_nans=True)
            xyz = np.stack([points['x'], points['y'], points['z']], axis=1).astype(np.float32)
            xyz.tofile(os.path.join(out_dir, 'scans', f'{stamp_ns(msg.header.stamp)}.bin'))
            scans += 1
        else:
            rows[name].append(row_of(name, msg))
    for name, values in rows.items():
        with open(os.path.join(out_dir, f'{name}_{chunk}.csv'), 'w') as f:
            for row in values:
                f.write(str(row[0]) + ',' + ','.join(f'{v:.9g}' for v in row[1:]) + '\n')
    return f'{os.path.basename(mcap)}: {scans} scans, ' + ', '.join(
        f'{len(v)} {k}' for k, v in rows.items())


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('rosbag_dir')
    parser.add_argument('dataset_dir')
    parser.add_argument('--jobs', type=int, default=os.cpu_count())
    parser.add_argument('--tables', default=','.join(('scans',) + TABLES))
    parser.add_argument('--navsat-topic', default=None)
    args = parser.parse_args()
    files = sorted(glob.glob(os.path.join(args.rosbag_dir, '*.mcap')))
    if not files:
        raise SystemExit(f'no mcap file in {args.rosbag_dir}')
    tables = set(args.tables.split(','))
    unknown = tables - set(('scans',) + TABLES)
    if unknown:
        raise SystemExit(f'unknown tables: {", ".join(sorted(unknown))}')
    os.makedirs(os.path.join(args.dataset_dir, 'scans'), exist_ok=True)
    n = len(files)
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        # chunks numbered in the order of the file names, not by their suffix: split bags name
        # every file ..._0.mcap
        for summary in pool.map(extract, files, [args.dataset_dir] * n, range(n), [tables] * n,
                                [args.navsat_topic] * n):
            print(summary, flush=True)


if __name__ == '__main__':
    main()
