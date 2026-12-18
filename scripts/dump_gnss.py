#!/usr/bin/env python3
"""Dump /sbg/ekf_nav (GNSS/INS navigation solution) straight out of the bag.

/imu/odometry only exists once the Ellipse-D has a full INS solution. The raw
navigation solution covers the whole run, and it carries the quality flags the
filter needs to decide whether a fix is usable:

  solution_mode 0..4 (4 = NAV_POSITION, nominal), position_valid,
  position_accuracy (1 sigma, ENU metres).

Positions are written as local ENU metres relative to the first valid fix, so
the output drops straight into the same offline replay as sbg.csv.

Usage: dump_gnss.py <bag_dir> <out_csv> [--stride N] [--end-s S]
"""
import argparse
import math

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

A = 6378137.0
E2 = 6.69437999014e-3


def enu(lat, lon, alt, lat0, lon0, alt0):
    """Local tangent plane about (lat0, lon0). Flat enough over a few km."""
    s = math.sin(math.radians(lat0))
    rn = A / math.sqrt(1 - E2 * s * s)          # prime vertical
    rm = rn * (1 - E2) / (1 - E2 * s * s)       # meridional
    e = math.radians(lon - lon0) * rn * math.cos(math.radians(lat0))
    n = math.radians(lat - lat0) * rm
    return e, n, alt - alt0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag_dir')
    ap.add_argument('out_csv')
    ap.add_argument('--topic', default='/sbg/ekf_nav')
    ap.add_argument('--stride', type=int, default=1)
    ap.add_argument('--end-s', type=float, default=None,
                    help='stop after this many seconds of bag time')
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
    t0 = ref = None
    modes = {}
    prev = None
    with open(args.out_csv, 'w') as f:
        f.write('t,x,y,z,ax,ay,az,mode,pos_valid\n')
        while r.has_next():
            _, data, ts = r.read_next()
            t = ts * 1e-9
            t0 = t0 if t0 is not None else t
            if args.end_s is not None and t - t0 > args.end_s:
                break
            n += 1
            if (n - 1) % args.stride:
                continue
            m = deserialize_message(data, msg_cls)
            st = m.status
            if hasattr(st, 'solution_mode'):
                # /sbg/ekf_nav: the INS solution and whether it trusts itself.
                mode = st.solution_mode
                valid = st.position_valid
                label = (f'mode={mode} pos_valid={valid} '
                         f'gps_pos_used={st.gps1_pos_used}')
            else:
                # /sbg/gps_pos: the raw GNSS fix, independent of the INS.
                # status 0 = SOL_COMPUTED, type 0 = NO_SOLUTION.
                mode = st.type
                valid = st.status == 0 and st.type != 0
                label = (f'status={st.status} type={st.type} '
                         f'sv_used={m.num_sv_used}')
            modes[mode] = modes.get(mode, 0) + 1
            # Key on the fix quality only. num_sv_used churns every sample and
            # would print a transition per message.
            key = (mode, valid)
            if key != prev:
                print(f'  t+{t - t0:8.1f}  {label}')
                prev = key
            if ref is None:
                # Anchor on the first fix that has a position at all; invalid
                # rows are still written, flagged, so a run can be inspected
                # before the INS ever converges.
                if not (m.latitude or m.longitude):
                    continue
                ref = (m.latitude, m.longitude, m.altitude)
            x, y, z = enu(m.latitude, m.longitude, m.altitude, *ref)
            a = m.position_accuracy
            f.write(f'{t},{x},{y},{z},{a.x},{a.y},{a.z},'
                    f'{mode},{int(valid)}\n')

    print(f'{args.topic}: {n} messages, span {t - t0:.1f} s')
    print('mode histogram:', dict(sorted(modes.items())))
    print(f'wrote {args.out_csv}')


if __name__ == '__main__':
    main()
