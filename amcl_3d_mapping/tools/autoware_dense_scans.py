#!/usr/bin/env python3
"""Rebuilds Autoware's concatenated LiDAR clouds of a rosbag as the dense scans of its dataset.

  autoware_dense_scans.py <rosbag_dir> <dataset_dir> --map <autoware_map_dir>
      --vehicle-model <model> --sensor-model <model> --vehicle-id <id>
      [--start S] [--duration S] [--voxel 0.1] [--domain-id 77] [--keep-recording]

Needs the environment of an Autoware workspace (source its install/setup.bash) and the dataset of
the bag (extract_autoware_dataset.py: its scans/ give the stamps). Autoware's sensing (the logging
simulator, sensing only) decodes and concatenates the bag's LiDAR packets while the bag plays in
real time; /sensing/lidar/concatenated/pointcloud is recorded with the localization scans, then
written into <dataset_dir>/scans_dense/<stamp_ns>.bin: float32 x, y, z in base_link, one point per
voxel (the first one, as Autoware's pickup-based voxel grid filter), each named by the stamp of the
localization scan within 20 ms of it (clouds without one are skipped).

The packets, the IMU and the vehicle status are played: the topics of the bag that end in
_packets under /sensing/lidar, the IMU topics under /sensing/imu and /vehicle/status/*_status.
DDS is kept on the loopback interface, in its own domain (--domain-id), so that a running
Autoware is not disturbed.

Prints "progress <fraction> <stage>" lines while it runs.
"""
import argparse
import glob
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import yaml

CONCATENATED = '/sensing/lidar/concatenated/pointcloud'
LOCALIZATION = '/localization/util/downsample/pointcloud'
CYCLONEDDS = """<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <Interfaces><NetworkInterface autodetermine="false" name="lo"/></Interfaces>
      <MaxMessageSize>65500B</MaxMessageSize>
    </General>
    <Discovery><ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>300</MaxAutoParticipantIndex></Discovery>
    <Internal><SocketReceiveBufferSize min="10MB"/>
      <Watermarks><WhcHigh>500kB</WhcHigh></Watermarks></Internal>
  </Domain>
</CycloneDDS>
"""


def progress(fraction, stage):
    print(f'progress {min(max(fraction, 0.0), 1.0):.3f} {stage}', flush=True)


def bag_topics(rosbag):
    """The bag's topics and its duration [s] (metadata.yaml)."""
    with open(os.path.join(rosbag, 'metadata.yaml')) as f:
        info = yaml.safe_load(f)['rosbag2_bagfile_information']
    topics = [t['topic_metadata']['name'] for t in info['topics_with_message_count']]
    return topics, info['duration']['nanoseconds'] * 1e-9


def played_topics(topics):
    played = [t for t in topics if t.startswith('/sensing/lidar/') and t.endswith('_packets')]
    if not played:
        raise RuntimeError('the bag has no LiDAR packets (/sensing/lidar/*_packets)')
    played += [t for t in topics if t.startswith('/sensing/imu/')]
    played += [t for t in topics if t.startswith('/vehicle/status/') and t.endswith('_status')]
    if LOCALIZATION not in topics:
        raise RuntimeError(f'the bag has no {LOCALIZATION} (the stamps of the dense scans)')
    return played + [LOCALIZATION]


def stop(process, grace):
    """SIGINT to the process group, then SIGKILL after `grace` seconds."""
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=grace)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()
    except ProcessLookupError:
        pass


def wait_for_topic(topic, env, timeout):
    """Until a node publishes `topic` (the sensing launched)."""
    start = time.time()
    while time.time() - start < timeout:
        listed = subprocess.run(['ros2', 'topic', 'list'], env=env, capture_output=True, text=True,
                                timeout=60)
        if topic in listed.stdout.split():
            return
        time.sleep(2.0)
    raise RuntimeError(f'Autoware did not publish {topic} within {timeout} s')


def record(args, recording, logs):
    """Plays the bag through Autoware's sensing and records the concatenated clouds."""
    topics, length = bag_topics(args.rosbag)
    played = played_topics(topics)
    duration = max(0.0, length - args.start) if args.duration is None else args.duration
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain_id))
    dds = os.path.join(logs, 'cyclonedds.xml')
    with open(dds, 'w') as f:
        f.write(CYCLONEDDS)
    env['CYCLONEDDS_URI'] = 'file://' + dds

    def start(name, command):
        log = open(os.path.join(logs, name + '.log'), 'w')
        return subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)

    launch = recorder = None
    try:
        progress(0.0, 'starting Autoware sensing')
        launch = start('launch', [
            'ros2', 'launch', 'autoware_launch', 'logging_simulator.launch.xml',
            f'map_path:={args.map}', f'vehicle_model:={args.vehicle_model}',
            f'sensor_model:={args.sensor_model}', f'vehicle_id:={args.vehicle_id}',
            'sensing:=true', 'localization:=false', 'perception:=false', 'planning:=false',
            'control:=false', 'map:=true', 'system:=false', 'rviz:=false',
            'launch_vehicle_interface:=true'])
        wait_for_topic(CONCATENATED, env, 180)
        time.sleep(5.0)  # the drivers' and the concatenation's subscriptions
        recorder = start('record', ['ros2', 'bag', 'record', '-s', 'mcap', '-o', recording,
                                    '--use-sim-time', CONCATENATED, LOCALIZATION])
        time.sleep(3.0)
        player = start('play', ['ros2', 'bag', 'play', args.rosbag, '--clock', '100',
                                '--start-offset', str(args.start), '--playback-duration',
                                str(duration), '--topics', *played])
        began = time.time()
        while player.poll() is None:
            progress((time.time() - began) / max(duration, 1.0),
                     f'playing the bag through Autoware ({duration / 60:.1f} min, real time)')
            time.sleep(5.0)
        if player.returncode != 0:
            raise RuntimeError(f'ros2 bag play failed (see {logs}/play.log)')
        time.sleep(5.0)  # the last clouds
    finally:
        stop(recorder, 15)
        stop(launch, 20)


def extract(recording, dataset, voxel):
    """The recorded clouds as the dataset's dense scans."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2

    out = os.path.join(dataset, 'scans_dense')
    os.makedirs(out, exist_ok=True)
    scans = np.array(sorted(
        int(os.path.splitext(f)[0]) for f in os.listdir(os.path.join(dataset, 'scans'))))
    if len(scans) < 2:
        raise RuntimeError(f'{dataset}/scans has no scans: extract the dataset first')
    files = sorted(glob.glob(os.path.join(recording, '*.mcap')))
    written = skipped = 0
    sizes = []
    for index, mcap in enumerate(files):
        progress(index / len(files), 'writing the dense scans')
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=mcap, storage_id='mcap'),
                    rosbag2_py.ConverterOptions('cdr', 'cdr'))
        reader.set_filter(rosbag2_py.StorageFilter(topics=[CONCATENATED]))
        while reader.has_next():
            _, data, _ = reader.read_next()
            msg = deserialize_message(data, PointCloud2)
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            i = int(np.clip(np.searchsorted(scans, stamp), 1, len(scans) - 1))
            nearest = min(scans[i - 1], scans[i], key=lambda s: abs(int(s) - stamp))
            if abs(int(nearest) - stamp) > 20_000_000:
                skipped += 1
                continue
            raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(-1, msg.point_step)
            offsets = {f.name: f.offset for f in msg.fields}
            xyz = np.stack([raw[:, offsets[a]:offsets[a] + 4].copy().view(np.float32)[:, 0]
                            for a in 'xyz'], axis=1)
            xyz = xyz[np.isfinite(xyz).all(axis=1)]
            key = np.floor(xyz / voxel).astype(np.int64) + (1 << 20)
            key = key[:, 0] << 42 | key[:, 1] << 21 | key[:, 2]
            _, first = np.unique(key, return_index=True)
            dense = xyz[np.sort(first)]
            dense.tofile(os.path.join(out, f'{int(nearest)}.bin'))
            written += 1
            sizes.append(len(dense))
    if written == 0:
        raise RuntimeError('no dense scan written: no concatenated cloud matched a localization '
                           'scan (did the sensing run? see the logs)')
    progress(1.0, 'writing the dense scans')
    print(f'{written} dense scans of {len(scans)} localization scans ({skipped} clouds without '
          f'one), points per scan: median {int(np.median(sizes))}, voxel {voxel} m', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('rosbag')
    parser.add_argument('dataset')
    parser.add_argument('--map', required=True, help="an Autoware map (the simulator's)")
    parser.add_argument('--vehicle-model', required=True)
    parser.add_argument('--sensor-model', required=True)
    parser.add_argument('--vehicle-id', required=True, help="the bag's vehicle (its calibration)")
    parser.add_argument('--start', type=float, default=0.0, help='[s] into the bag')
    parser.add_argument('--duration', type=float, help='[s] to play (default: to the end)')
    parser.add_argument('--voxel', type=float, default=0.1, help='[m]')
    parser.add_argument('--domain-id', type=int, default=77)
    parser.add_argument('--keep-recording', action='store_true',
                        help='keep the recorded clouds (<dataset_dir>/recording_dense)')
    args = parser.parse_args()
    if not os.path.isdir(os.path.join(args.dataset, 'scans')):
        sys.exit(f'{args.dataset}/scans not found: extract the dataset first')
    recording = os.path.join(args.dataset, 'recording_dense')
    if os.path.exists(recording):
        shutil.rmtree(recording)
    logs = tempfile.mkdtemp(prefix='dense_scans_', dir=args.dataset)
    try:
        record(args, recording, logs)
        extract(recording, args.dataset, args.voxel)
    except (RuntimeError, OSError) as e:
        sys.exit(f'error: {e} (logs: {logs})')
    if not args.keep_recording:
        shutil.rmtree(recording)
    shutil.rmtree(logs)


if __name__ == '__main__':
    main()
