#!/usr/bin/env python3
"""Build a semi-synthetic dataset: real LIO, GNSS simulated from a reference.

For a bag with a good reference trajectory (RTK/INS) but no usable raw GNSS
for this pipeline. The LIO is real (a lossless benchmark_bag CSV); the fixes
are the reference plus DGPS-like error -- a slow Gauss-Markov drift (the part
that makes real DGPS hard) plus white noise -- and the course comes from the
reference velocity. The run is scored against the reference (truth.csv), not
against the noisy fixes. Deterministic (fixed seed).

usage: make_semisynth.py <benchmark_lio.csv> <reference.csv> <out_dir>
reference.csv: t,x,y,z,qw,qx,qy,qz (epoch s, metric grid coordinates).
The LIO clock is aligned to the reference by matching speed profiles.
"""
import math
import os
import sys

import numpy as np

FIX_HZ, SIGMA_DRIFT, TAU, SIGMA_WHITE, SIGMA_Z, SIGMA_V = 5.0, 0.8, 60.0, 0.3, 1.5, 0.05


def rpy(qw, qx, qy, qz):
    return (math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy)),
            math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx)))),
            math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))


def speed(t, P, grid):
    s = np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1) / np.diff(t)
    return np.interp(grid, t[1:], s)


def main():
    lio_path, ref_path, out = sys.argv[1:4]
    os.makedirs(out, exist_ok=True)
    lio = np.genfromtxt(lio_path, delimiter=',', names=True, invalid_raise=False)
    lio = lio[~np.isnan(lio['qz'])]
    ref = np.genfromtxt(ref_path, delimiter=',', names=True)
    _, keep = np.unique(ref['t'], return_index=True)   # the reference repeats stamps
    ref = ref[keep]
    R = np.c_[ref['x'], ref['y'], ref['z']]
    R -= R[0]

    # LIO clock -> epoch: coarse from the starts, refined by speed-profile match.
    tl, L = lio['timestamp'], np.c_[lio['x'], lio['y'], lio['z']]
    grid = np.arange(ref['t'][0] + 5, ref['t'][-1] - 5, 0.1)
    sr = speed(ref['t'], R, grid)
    base = ref['t'][0] - tl[0]
    best = min(np.arange(-10, 10, 0.01),
               key=lambda d: np.mean((speed(tl + base + d, L, grid) - sr) ** 2))
    offset = base + best
    print(f'LIO clock offset {offset:.3f} s (speed-matched, {best:+.2f} s from the start gap)')
    t_lio = tl + offset

    with open(os.path.join(out, 'lio.csv'), 'w') as f:
        f.write('t,x,y,z,roll,pitch,yaw\n')
        for i in range(len(lio)):
            ro, pi, ya = rpy(lio['qw'][i], lio['qx'][i], lio['qy'][i], lio['qz'][i])
            f.write(f'{t_lio[i]:.6f},{L[i,0]:.6f},{L[i,1]:.6f},{L[i,2]:.6f},{ro:.9f},{pi:.9f},{ya:.9f}\n')

    t_fix = np.arange(ref['t'][0], ref['t'][-1], 1.0 / FIX_HZ)
    truth = np.c_[[np.interp(t_fix, ref['t'], R[:, k]) for k in range(3)]].T
    rng = np.random.default_rng(7)
    a = math.exp(-1.0 / (FIX_HZ * TAU))
    drift = np.zeros((len(t_fix), 3))
    for i in range(1, len(t_fix)):
        drift[i] = a * drift[i - 1] + math.sqrt(1 - a * a) * rng.normal(0, 1, 3) * [SIGMA_DRIFT, SIGMA_DRIFT, SIGMA_Z]
    fixes = truth + drift + rng.normal(0, 1, truth.shape) * [SIGMA_WHITE, SIGMA_WHITE, SIGMA_WHITE]
    acc = [math.hypot(SIGMA_DRIFT, SIGMA_WHITE)] * 2 + [math.hypot(SIGMA_Z, SIGMA_WHITE)]
    with open(os.path.join(out, 'gnss.csv'), 'w') as f, open(os.path.join(out, 'truth.csv'), 'w') as g:
        f.write('t,x,y,z,ax,ay,az,mode,pos_valid\n')
        g.write('t,x,y,z,ax,ay,az,mode,pos_valid\n')
        for i, t in enumerate(t_fix):
            f.write(f'{t:.6f},{fixes[i,0]:.4f},{fixes[i,1]:.4f},{fixes[i,2]:.4f},'
                    f'{acc[0]:.3f},{acc[1]:.3f},{acc[2]:.3f},4,1\n')
            g.write(f'{t:.6f},{truth[i,0]:.4f},{truth[i,1]:.4f},{truth[i,2]:.4f},0,0,0,0,1\n')

    # Course from the reference velocity (central differences), with velocity noise.
    v = np.gradient(truth[:, :2], t_fix, axis=0) + rng.normal(0, SIGMA_V, (len(t_fix), 2))
    with open(os.path.join(out, 'gpsvel.csv'), 'w') as f:
        f.write('t,speed,course_enu,course_std\n')
        for i, t in enumerate(t_fix):
            sp = math.hypot(v[i, 0], v[i, 1])
            f.write(f'{t:.6f},{sp:.4f},{math.atan2(v[i,1], v[i,0]):.6f},'
                    f'{math.atan2(SIGMA_V * math.sqrt(2), sp) if sp > 1e-3 else math.pi:.6f}\n')
    dist = np.sum(np.linalg.norm(np.diff(truth[:, :2], axis=0), axis=1))
    print(f'{len(t_fix)} fixes over {t_fix[-1] - t_fix[0]:.0f} s, {dist / 1000:.2f} km; wrote {out}')


if __name__ == '__main__':
    main()
