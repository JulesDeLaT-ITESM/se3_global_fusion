#!/usr/bin/env python3
"""Print topics, types, message counts and duration of a rosbag2 (mcap or db3).

Step 1 of the DEMO plan: confirm what /lio/odometry and /sbg/* actually are.
Usage: inspect_bag.py <bag_dir> [--peek TOPIC]
"""
import argparse
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py


def reader_for(bag_dir):
    r = rosbag2_py.SequentialReader()
    storage = 'mcap' if any(p.endswith('.mcap') for p in _files(bag_dir)) else 'sqlite3'
    r.open(
        rosbag2_py.StorageOptions(uri=bag_dir, storage_id=storage),
        rosbag2_py.ConverterOptions('', ''),
    )
    return r


def _files(bag_dir):
    import os
    return os.listdir(bag_dir)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag_dir')
    ap.add_argument('--peek', help='print the first message of this topic')
    args = ap.parse_args()

    r = reader_for(args.bag_dir)
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    meta = r.get_metadata()

    print(f'duration: {meta.duration.nanoseconds / 1e9:.1f} s   '
          f'messages: {meta.message_count}')
    print(f'{"topic":<45} {"type":<45} {"count":>10}  {"Hz":>7}')
    dur = meta.duration.nanoseconds / 1e9 or 1.0
    for t in sorted(meta.topics_with_message_count, key=lambda x: -x.message_count):
        info = t.topic_metadata
        print(f'{info.name:<45} {info.type:<45} {t.message_count:>10}  '
              f'{t.message_count / dur:>7.1f}')

    if args.peek:
        if args.peek not in types:
            sys.exit(f'topic {args.peek} not in bag')
        r2 = reader_for(args.bag_dir)
        r2.set_filter(rosbag2_py.StorageFilter(topics=[args.peek]))
        msg_cls = get_message(types[args.peek])
        _, data, _ = r2.read_next()
        print('\n--- first message of', args.peek, '---')
        print(deserialize_message(data, msg_cls))


if __name__ == '__main__':
    main()
