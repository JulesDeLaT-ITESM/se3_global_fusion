#!/usr/bin/env python3
"""Dump the Ellipse-D odometry track straight out of the bag, no ROS graph.

Answers two DEMO questions without running the pipeline:
  - when does the INS solution actually become valid (position stops being
    identically zero, covariance collapses)?
  - what does the global reference trajectory look like, for the figures?

Usage: dump_sbg.py <bag_dir> <out_csv> [--topic /imu/odometry] [--stride N]
"""
import argparse
import math

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py


def rpy(q):
    sinr = 2 * (q.w * q.x + q.y * q.z)
    cosr = 1 - 2 * (q.x * q.x + q.y * q.y)
    sinp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))
    siny = 2 * (q.w * q.z + q.x * q.y)
    cosy = 1 - 2 * (q.y * q.y + q.z * q.z)
    return math.atan2(sinr, cosr), math.asin(sinp), math.atan2(siny, cosy)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag_dir')
    ap.add_argument('out_csv')
    ap.add_argument('--topic', default='/imu/odometry')
    ap.add_argument('--stride', type=int, default=1)
    args = ap.parse_args()

    r = rosbag2_py.SequentialReader()
    r.open(
        rosbag2_py.StorageOptions(uri=args.bag_dir, storage_id='mcap'),
        rosbag2_py.ConverterOptions('', ''),
    )
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    if args.topic not in types:
        raise SystemExit(f'{args.topic} not in bag')
    msg_cls = get_message(types[args.topic])
    r.set_filter(rosbag2_py.StorageFilter(topics=[args.topic]))

    n = 0
    t_first = t_last = None
    first_nonzero = None
    with open(args.out_csv, 'w') as f:
        f.write('t,x,y,z,roll,pitch,yaw,cxx,cyy,czz,crr,cpp,cyy_rot\n')
        while r.has_next():
            _, data, _ = r.read_next()
            n += 1
            if (n - 1) % args.stride:
                continue
            m = deserialize_message(data, msg_cls)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            t_first = t_first if t_first is not None else t
            t_last = t
            p = m.pose.pose.position
            ro, pi, ya = rpy(m.pose.pose.orientation)
            c = m.pose.covariance
            if first_nonzero is None and (p.x or p.y or p.z):
                first_nonzero = t
            f.write(f'{t},{p.x},{p.y},{p.z},{ro},{pi},{ya},'
                    f'{c[0]},{c[7]},{c[14]},{c[21]},{c[28]},{c[35]}\n')

    print(f'{args.topic}: {n} messages')
    print(f'span: {t_first:.3f} .. {t_last:.3f}  ({t_last - t_first:.1f} s)')
    if first_nonzero is None:
        print('position never leaves the origin')
    else:
        print(f'first non-zero position at t={first_nonzero:.3f} '
              f'(+{first_nonzero - t_first:.1f} s into the topic)')
    print(f'wrote {args.out_csv}')


if __name__ == '__main__':
    main()
