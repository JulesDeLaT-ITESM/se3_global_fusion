#!/usr/bin/env python3
"""Convert a Leg-KILO stream_replay odometry.csv into the lio.csv the filter reads.

stream_replay.sh logs the pose as a quaternion on the Ouster sensor clock, with
the matching bag clock alongside. offline_filter wants roll/pitch/yaw on epoch
time, so the sensor->epoch offset is taken from the run itself rather than
carried as a constant: it is the median of (bag_clock - sensor_stamp), which is
robust to the per-scan processing latency that makes any single row too late.

A lossless Leg-KILO benchmark_bag CSV (BENCH_OUSTER_PACKETS=1) has no bag
clock, so pass the offset of any replay of the same bag instead:

Usage: zfix_to_lio.py <run_dir> <out_csv>
       zfix_to_lio.py <benchmark.csv> <out_csv> --offset <s>
"""
import math
import sys

import numpy as np


def rpy(qw, qx, qy, qz):
    sinr = 2 * (qw * qx + qy * qz)
    cosr = 1 - 2 * (qx * qx + qy * qy)
    sinp = max(-1.0, min(1.0, 2 * (qw * qy - qz * qx)))
    siny = 2 * (qw * qz + qx * qy)
    cosy = 1 - 2 * (qy * qy + qz * qz)
    return math.atan2(sinr, cosr), math.asin(sinp), math.atan2(siny, cosy)


def main():
    run, out = sys.argv[1], sys.argv[2]
    if len(sys.argv) == 5 and sys.argv[3] == '--offset':
        d = np.genfromtxt(run, delimiter=',', names=True, invalid_raise=False)
        d = d[~np.isnan(d['qz'])]
        sensor, offset = d['timestamp'], float(sys.argv[4])
    else:
        d = np.genfromtxt(run + '/odometry.csv', delimiter=',', names=True, invalid_raise=False)
        sensor = d['sensor_stamp_ns'] * 1e-9
        offset = float(np.median(d['bag_clock_ns'] * 1e-9 - sensor))
    t = sensor + offset
    with open(out, 'w') as f:
        f.write('t,x,y,z,roll,pitch,yaw\n')
        for i in range(len(t)):
            ro, pi, ya = rpy(d['qw'][i], d['qx'][i], d['qy'][i], d['qz'][i])
            f.write(f"{t[i]:.9f},{d['x'][i]:.9f},{d['y'][i]:.9f},{d['z'][i]:.9f},"
                    f'{ro:.9f},{pi:.9f},{ya:.9f}\n')
    print(f'{len(t)} poses, sensor->epoch offset {offset:.6f} s, '
          f'span {t[-1] - t[0]:.1f} s')
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
