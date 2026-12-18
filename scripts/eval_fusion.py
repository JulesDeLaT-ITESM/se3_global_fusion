#!/usr/bin/env python3
"""Score an offline_filter / fusion_node run: what the error tables miss as well as what they show.

  error   fused position against the fixes (outside any outage)
  yaw     fused heading against GNSS course, above 5 m/s -- the pose can sit on
          the fixes while pointing the wrong way, which only the scans reveal
  accel   p99 of implied acceleration: a vehicle feels jumps the error hides
  outage  max and final error inside the --drop window, where the filter runs
          open-loop on the LIO

Usage: eval_fusion.py <out_dir> <gnss.csv> <gpsvel.csv> [--drop a b]
--drop is in seconds from the first fix, as offline_filter's --drop-start/end.
Score a node run against the gnss.csv/gpsvel.csv it logged itself (its frame).
"""
import sys

import numpy as np


def metrics(out, gnss_csv, vel_csv, drop=None, truth_csv=None):
    """Dict of scores. truth_csv (same format as gnss.csv) replaces the fixes
    as the reference, for semi-synthetic data where the fixes are noisy."""
    f = np.genfromtxt(out + '/fused.csv', delimiter=',', names=True)
    g = np.genfromtxt(truth_csv or gnss_csv, delimiter=',', names=True)
    g = g[(g['pos_valid'] == 1) & (g['t'] >= f['t'][0]) & (g['t'] <= f['t'][-1])]
    v = np.genfromtxt(vel_csv, delimiter=',', names=True)
    g0 = np.genfromtxt(gnss_csv, delimiter=',', names=True)
    t0 = min(f['t'][0], g0['t'][0])  # offline_filter's origin for --drop

    P = np.c_[[np.interp(g['t'], f['t'], f[k]) for k in 'xyz']].T
    E = P - np.c_[g['x'], g['y'], g['z']]
    exy, ez = np.linalg.norm(E[:, :2], axis=1), E[:, 2]
    rel = g['t'] - t0
    inside = (rel >= drop[0]) & (rel <= drop[1]) if drop else np.zeros(len(rel), bool)
    o = ~inside

    mv = (v['speed'] > 5) & (v['t'] >= f['t'][0]) & (v['t'] <= f['t'][-1])
    yaw = np.interp(v['t'][mv], f['t'], np.unwrap(f['yaw']))
    dy = np.degrees(np.angle(np.exp(1j * (yaw - v['course_enu'][mv]))))

    dt = np.diff(f['t'])
    vel = np.diff(np.c_[f['x'], f['y'], f['z']], axis=0) / dt[:, None]
    acc = np.linalg.norm(np.diff(vel, axis=0), axis=1) / dt[1:]

    m = {
        'err_xy_med': float(np.median(exy[o])), 'err_xy_p90': float(np.percentile(exy[o], 90)),
        'err_xy_max': float(exy[o].max()), 'err_z_med': float(np.median(np.abs(ez[o]))),
        'err_z_max': float(np.abs(ez[o]).max()),
        'yaw_mean_deg': float(dy.mean()) if len(dy) else float('nan'),
        'yaw_std_deg': float(dy.std()) if len(dy) else float('nan'),
        # yaw_std is a weak target on a short log: cedes_semisynth has ~52
        # samples above 5 m/s, so a couple of outliers set it (median |dy| is
        # 0.7 deg against a std of 8). yaw_rob is the robust twin (1.4826 * MAD,
        # which equals sigma for a normal); yaw_n says how much data it rests on.
        'yaw_rob_deg': float(1.4826 * np.median(np.abs(dy - np.median(dy)))) if len(dy) else float('nan'),
        'yaw_n': int(len(dy)),
        'accel_p99': float(np.percentile(acc, 99)), 'accel_max': float(acc.max()),
    }
    if drop and inside.any():
        m.update({'outage_xy_max': float(exy[inside].max()), 'outage_xy_end': float(exy[inside][-1]),
                  'outage_z_max': float(np.abs(ez[inside]).max())})
    return m


def main():
    out, gnss_csv, vel_csv = sys.argv[1:4]
    drop = [float(x) for x in sys.argv[sys.argv.index('--drop') + 1:][:2]] if '--drop' in sys.argv else None
    m = metrics(out, gnss_csv, vel_csv, drop)
    print(f"error xy  med {m['err_xy_med']:6.2f}  p90 {m['err_xy_p90']:6.2f}  max {m['err_xy_max']:8.2f} m"
          f" | z med {m['err_z_med']:5.2f}  max {m['err_z_max']:7.2f} m")
    print(f"yaw vs course  mean {m['yaw_mean_deg']:6.2f}  std {m['yaw_std_deg']:5.2f}  "
          f"robust {m['yaw_rob_deg']:5.2f} deg  (n={m['yaw_n']})")
    print(f"accel p99 {m['accel_p99']:7.2f}  max {m['accel_max']:9.1f} m/s^2")
    if 'outage_xy_max' in m:
        print(f"outage {drop[0]:.0f}-{drop[1]:.0f} s: xy max {m['outage_xy_max']:6.2f}  "
              f"end {m['outage_xy_end']:6.2f} m | z max {m['outage_z_max']:5.2f} m")


if __name__ == '__main__':
    main()
