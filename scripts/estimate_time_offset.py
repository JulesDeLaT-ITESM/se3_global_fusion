#!/usr/bin/env python3
"""Measure the Ouster sensor clock vs epoch offset for a bag.

Leg-KILO deskews with the Ouster per-point sensor timestamps, so the Ouster
driver must keep its native timestamp mode and Leg-KILO's odometry comes out
stamped in seconds-since-sensor-boot. The Ellipse-D stamps epoch. Without a
correction the two streams sit ~1.79e9 s apart and every measurement is gated.

The bag holds /ouster/imu decoded live (header = sensor clock) alongside its
record timestamp (epoch), so the mapping is read directly:

    t_epoch = t_sensor + A + B * (t_sensor - t0)

A is the offset at the first sample, B the relative drift rate. Both matter:
the sensor oscillator drifts tens of ppm, which is over 100 ms across an hour
-- larger than max_measurement_delay_s.

Usage: estimate_time_offset.py <bag_dir> [--topic /ouster/imu] [--stride 400]
"""
import argparse

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag_dir')
    ap.add_argument('--topic', default='/ouster/imu')
    ap.add_argument('--stride', type=int, default=400)
    args = ap.parse_args()

    r = rosbag2_py.SequentialReader()
    r.open(
        rosbag2_py.StorageOptions(uri=args.bag_dir, storage_id='mcap'),
        rosbag2_py.ConverterOptions('', ''),
    )
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    if args.topic not in types:
        raise SystemExit(f'{args.topic} not in bag')
    cls = get_message(types[args.topic])
    r.set_filter(rosbag2_py.StorageFilter(topics=[args.topic]))

    sensor, epoch = [], []
    n = 0
    while r.has_next():
        _, data, recv = r.read_next()
        n += 1
        if n % args.stride:
            continue
        m = deserialize_message(data, cls)
        sensor.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        epoch.append(recv / 1e9)

    s = np.array(sensor)
    e = np.array(epoch)
    if len(s) < 10:
        raise SystemExit(f'only {len(s)} samples')

    t0 = s[0]
    B, A = np.polyfit(s - t0, e - s, 1)
    resid = (e - s) - (A + B * (s - t0))

    print(f'samples              : {len(s)} of {n} messages')
    print(f'sensor clock span    : {s[-1] - s[0]:.1f} s')
    print(f'offset A (at t0)     : {A:.6f} s')
    print(f'drift rate B         : {B:.3e}  ({B * 1e6:.1f} ppm, '
          f'{B * (s[-1] - s[0]) * 1000:.1f} ms over the run)')
    print(f'residual after fit   : rms {resid.std() * 1000:.2f} ms, '
          f'max {np.abs(resid).max() * 1000:.2f} ms')
    print(f'constant-only error  : max {np.abs((e - s) - np.median(e - s)).max() * 1000:.1f} ms')
    print()
    print('# node (constant term only)')
    print(f'    lio_time_offset_s: {A:.6f}')
    print('# offline_filter (adds the drift term)')
    print(f'    --lio-time-rate {B:.6e}')


if __name__ == '__main__':
    main()
