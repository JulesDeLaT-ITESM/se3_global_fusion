#!/usr/bin/env python3
"""Dump /sbg/gps_hdt (GNSS true heading) from the bag.

Heading is the direction the position-only update cannot observe from a single
fix, so whether this topic is usable decides whether the fused attitude can be
trusted at all. A single-antenna unit still publishes the topic; what says it is
real is true_heading_acc (180 deg means no solution).

Usage: dump_hdt.py <bag_dir> <out_csv> [--end-s S]
"""
import argparse

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag_dir')
    ap.add_argument('out_csv')
    ap.add_argument('--topic', default='/sbg/gps_hdt')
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

    n = good = 0
    t0 = None
    with open(args.out_csv, 'w') as f:
        f.write('t,heading_deg,heading_acc_deg,pitch_deg,status,baseline,sv_used\n')
        while r.has_next():
            _, data, ts = r.read_next()
            t = ts * 1e-9
            t0 = t0 if t0 is not None else t
            if args.end_s is not None and t - t0 > args.end_s:
                break
            m = deserialize_message(data, msg_cls)
            n += 1
            if m.true_heading_acc < 10.0:
                good += 1
            f.write(f'{t},{m.true_heading},{m.true_heading_acc},{m.pitch},'
                    f'{m.status},{m.baseline},{m.num_sv_used}\n')
    print(f'{args.topic}: {n} messages, {good} with acc < 10 deg ({100.0 * good / max(n, 1):.1f} %)')
    print(f'wrote {args.out_csv}')


if __name__ == '__main__':
    main()
