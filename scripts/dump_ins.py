#!/usr/bin/env python3
"""Dump the Ellipse-D INS solution (/sbg/ekf_nav + /sbg/ekf_quat) to one csv.

The offline twin of fusion_node's onNav: each navigation sample, decimated to
the LIO rate, paired with the attitude sample nearest its header stamp
(<= 10 ms), with the solution flags kept so the replay can gate like the node.
Positions are local ENU metres about the first /sbg/gps_pos fix, the same
origin dump_gnss.py gives gnss.csv, so INS and GNSS share one frame.
Quaternions are taken as the driver publishes them (ENU), as the node does.

`t` is the bag receive time (as in gnss.csv); `t_hdr` the header stamp.

Usage: dump_ins.py <bag_dir> <out_csv> [--rate-hz 10]
"""
import argparse
import bisect
import math

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

from dump_gnss import enu
from dump_sbg import rpy

NAV, QUAT, FIX = '/sbg/ekf_nav', '/sbg/ekf_quat', '/sbg/gps_pos'


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag_dir')
    ap.add_argument('out_csv')
    ap.add_argument('--rate-hz', type=float, default=10.0)
    args = ap.parse_args()

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=args.bag_dir, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    cls = {k: get_message(types[k]) for k in (NAV, QUAT, FIX)}
    r.set_filter(rosbag2_py.StorageFilter(topics=[NAV, QUAT, FIX]))

    ref = None
    navs, quats = [], []  # quats: (t_hdr, roll, pitch, yaw, sr, sp, sy)
    last = -math.inf
    while r.has_next():
        topic, data, ts = r.read_next()
        m = deserialize_message(data, cls[topic])
        if topic == FIX:
            if ref is None and (m.latitude or m.longitude):
                ref = (m.latitude, m.longitude, m.altitude)
        elif topic == QUAT:
            q = m.quaternion
            a = m.accuracy
            quats.append((stamp(m), *rpy(q), a.x, a.y, a.z))
        else:
            th = stamp(m)
            if th - last < 1.0 / args.rate_hz:
                continue
            last = th
            navs.append((ts * 1e-9, th, m))

    if ref is None:
        raise SystemExit(f'no {FIX} fix in bag')
    quats.sort()
    qt = [q[0] for q in quats]
    rows = skipped = 0
    with open(args.out_csv, 'w') as f:
        f.write('t,t_hdr,x,y,z,roll,pitch,yaw,sx,sy,sz,sroll,spitch,syaw,'
                'mode,pos_valid,att_valid,hdg_valid\n')
        for t, th, m in navs:
            i = bisect.bisect_left(qt, th)
            near = [j for j in (i - 1, i) if 0 <= j < len(qt)]
            j = min(near, key=lambda j: abs(qt[j] - th)) if near else None
            if j is None or abs(qt[j] - th) > 0.01 or not (m.latitude or m.longitude):
                skipped += 1
                continue
            x, y, z = enu(m.latitude, m.longitude, m.altitude, *ref)
            p = m.position_accuracy
            s = m.status
            _, roll, pitch, yaw, sr, sp, sy = quats[j]
            f.write(f'{t},{th},{x},{y},{z},{roll},{pitch},{yaw},'
                    f'{p.x},{p.y},{p.z},{sr},{sp},{sy},'
                    f'{s.solution_mode},{int(s.position_valid)},'
                    f'{int(s.attitude_valid)},{int(s.heading_valid)}\n')
            rows += 1
    print(f'ref {ref}; {len(quats)} quats; wrote {rows} rows, skipped {skipped}')


if __name__ == '__main__':
    main()
