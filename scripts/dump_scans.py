#!/usr/bin/env python3
"""Save decoded Ouster scans, subsampled, for the trajectory viewer.

Subscribes to /ouster/points while a bag plays through the ouster_ros decoder
and keeps one scan every --every seconds, voxel-downsampled. Leg-KILO is not in
the loop, so the bag can play faster than real time.

Each scan is stored in sensor-clock seconds, which is what lio.csv carries
before its epoch offset, so the viewer can place a scan at the fused pose of
the same instant.

Usage: dump_scans.py <out.npz> [--every 2.0] [--voxel 0.5] [--max-range 80]
"""
import argparse

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


def voxel_down(p, size):
    if size <= 0 or len(p) == 0:
        return p
    keys = np.floor(p / size).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return p[np.sort(idx)]


class Dumper(Node):
    def __init__(self, args):
        super().__init__('scan_dumper')
        self.args = args
        self.scans = []
        self.stamps = []
        self.last = None
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(PointCloud2, '/ouster/points', self.cb, qos)
        self.create_timer(10.0, lambda: self.get_logger().info(f'scans {len(self.scans)}'))

    def cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last is not None and t - self.last < self.args.every:
            return
        self.last = t
        # read_points_numpy refuses an Ouster cloud: its fields mix float32 with
        # uint32/uint16, and that helper needs one datatype across all of them.
        s = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        p = np.stack([s['x'], s['y'], s['z']], axis=1).astype(np.float64)
        p = p[np.isfinite(p).all(axis=1)]
        p = p[np.linalg.norm(p, axis=1) < self.args.max_range]
        p = voxel_down(p, self.args.voxel)
        self.scans.append(p.astype(np.float32))
        self.stamps.append(t)

    def save(self):
        if not self.scans:
            self.get_logger().warn('no scans captured')
            return
        counts = np.array([len(s) for s in self.scans], dtype=np.int64)
        # Flat little-endian blob rather than npz, so trajectory_viewer.cpp can
        # read it with three fread calls and no archive library:
        #   int64 n | float64 stamps[n] | int64 counts[n] | float32 xyz[sum]
        with open(self.args.out, 'wb') as f:
            np.array([len(self.scans)], dtype=np.int64).tofile(f)
            np.array(self.stamps, dtype=np.float64).tofile(f)
            counts.tofile(f)
            np.concatenate(self.scans).astype(np.float32).tofile(f)
        self.get_logger().info(
            f'wrote {self.args.out}: {len(self.scans)} scans, {counts.sum()} points')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--every', type=float, default=2.0)
    ap.add_argument('--voxel', type=float, default=0.5)
    ap.add_argument('--max-range', type=float, default=80.0)
    args = ap.parse_args()
    rclpy.init()
    n = Dumper(args)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.save()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
