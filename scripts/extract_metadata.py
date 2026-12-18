#!/usr/bin/env python3
"""Extract /ouster/metadata from a bag into a JSON file.

The sensor config is published once, at bag start. Any `ros2 bag play
--start-offset` skips it, and the ouster_ros replay component then blocks
waiting for it and never produces a point cloud. Passing the same content as
`metadata:=<file>` makes replay work from an arbitrary offset.

Usage: extract_metadata.py <bag_dir> <out_json> [--topic /ouster/metadata]
"""
import argparse

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag_dir')
    ap.add_argument('out_json')
    ap.add_argument('--topic', default='/ouster/metadata')
    args = ap.parse_args()

    r = rosbag2_py.SequentialReader()
    r.open(
        rosbag2_py.StorageOptions(uri=args.bag_dir, storage_id='mcap'),
        rosbag2_py.ConverterOptions('', ''),
    )
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    if args.topic not in types:
        raise SystemExit(f'{args.topic} not in bag')
    r.set_filter(rosbag2_py.StorageFilter(topics=[args.topic]))
    _, data, _ = r.read_next()
    msg = deserialize_message(data, get_message(types[args.topic]))
    with open(args.out_json, 'w') as f:
        f.write(msg.data)
    print(f'wrote {args.out_json} ({len(msg.data)} bytes)')


if __name__ == '__main__':
    main()
