#!/usr/bin/env python3
"""Dump /sbg/gps_vel as a heading source.

Yaw is the direction a position-only update cannot observe from one fix, and on
a single-antenna unit /sbg/gps_hdt does not provide it either (on the Porsche
bag its baseline wanders 0-4.6 m and its heading sits 58 deg off course, so it
is not a solution at all). GNSS velocity is the heading a single-antenna system
really has: course over ground equals vehicle heading while moving, up to
sideslip.

Course is written in the ENU convention used everywhere else here -- radians
counter-clockwise from east -- not the driver's compass degrees.

Usage: dump_gpsvel.py <bag_dir> <out_csv> [--end-s S]
"""
import argparse
import math

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag_dir')
    ap.add_argument('out_csv')
    ap.add_argument('--topic', default='/sbg/gps_vel')
    ap.add_argument('--end-s', type=float, default=None)
    args = ap.parse_args()

    r = rosbag2_py.SequentialReader()
    r.open(
        rosbag2_py.StorageOptions(uri=args.bag_dir, storage_id='mcap'),
        rosbag2_py.ConverterOptions('', ''),
    )
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    msg_cls = get_message(types[args.topic])
    r.set_filter(rosbag2_py.StorageFilter(topics=[args.topic]))

    n = moving = 0
    t0 = None
    with open(args.out_csv, 'w') as f:
        f.write('t,speed,course_enu,course_std,vx,vy,vz,vel_status,vel_type\n')
        while r.has_next():
            _, data, ts = r.read_next()
            t = ts * 1e-9
            t0 = t0 if t0 is not None else t
            if args.end_s is not None and t - t0 > args.end_s:
                break
            m = deserialize_message(data, msg_cls)
            n += 1
            v = m.velocity
            # The driver reports ENU here: x east, y north, z up.
            speed = math.hypot(v.x, v.y)
            course = math.atan2(v.y, v.x)
            a = m.velocity_accuracy
            # Heading uncertainty from velocity uncertainty: an error of sigma_v
            # across a speed v subtends atan(sigma_v / v). Meaningless at rest,
            # which is why consumers must gate on speed.
            sv = math.hypot(a.x, a.y)
            std = math.atan2(sv, speed) if speed > 1e-3 else math.pi
            if speed > 2.0:
                moving += 1
            f.write(f'{t},{speed},{course},{std},{v.x},{v.y},{v.z},'
                    f'{m.status.vel_status},{m.status.vel_type}\n')
    print(f'{args.topic}: {n} messages, {moving} with speed > 2 m/s')
    print(f'wrote {args.out_csv}')


if __name__ == '__main__':
    main()
