#!/usr/bin/env python3
"""Recover the SBG/LIO body extrinsic and the map->odom alignment from a run.

The filter models  sbg = T_map_odom * lio * E.  Both unknowns are estimated
here from the two logged tracks, offline:

  1. T_map_odom from the POSITION tracks alone. Positions obey
     t_sbg = R_X t_lio + t_X regardless of E's rotation (the lever arm is a
     sub-metre effect, well under the ~1.2 m GNSS noise, so it is neglected and
     E is treated as rotation-only). That is a rigid Procrustes fit.
  2. E's rotation from the ATTITUDE tracks, given R_X:
     R_sbg = R_X R_lio R_E  =>  R_E = R_lio^T R_X^T R_sbg, averaged over samples.

Rotation-only hand-eye (A X = X B) is deliberately avoided: a road vehicle
turns almost entirely about the vertical, so the rotation axes are nearly
parallel and R_E is not observable that way.

Usage: estimate_extrinsic.py <csv_dir> [--max-dt 0.02] [--min-speed 2.0]
"""
import argparse
import sys
from pathlib import Path

import numpy as np


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = (np.cos(r), np.sin(r), np.cos(p),
                              np.sin(p), np.cos(y), np.sin(y))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def R_to_rpy(R):
    return np.array([
        np.arctan2(R[2, 1], R[2, 2]),
        np.arcsin(-np.clip(R[2, 0], -1.0, 1.0)),
        np.arctan2(R[1, 0], R[0, 0]),
    ])


def load(path):
    d = np.genfromtxt(path, delimiter=',', names=True, invalid_raise=False)
    if d is None or d.size == 0:
        sys.exit(f'{path} is empty')
    return d


def procrustes(src, dst):
    """Rigid R,t minimising ||dst - (R src + t)||, no scaling (Umeyama)."""
    cs, cd = src.mean(0), dst.mean(0)
    H = (src - cs).T @ (dst - cd)
    U, _, Vt = np.linalg.svd(H)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ D @ U.T
    return R, cd - R @ cs


def mean_rotation(Rs):
    """Chordal mean of rotations: SVD-project the arithmetic mean."""
    U, _, Vt = np.linalg.svd(np.mean(Rs, axis=0))
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    return U @ D @ Vt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv_dir')
    ap.add_argument('--max-dt', type=float, default=0.02)
    ap.add_argument('--min-speed', type=float, default=2.0,
                    help='skip samples slower than this (m/s); a stationary '
                         'vehicle constrains nothing and GNSS noise dominates')
    args = ap.parse_args()

    d = Path(args.csv_dir)
    lio, sbg = load(d / 'lio.csv'), load(d / 'sbg.csv')

    # Nearest-timestamp match, SBG onto the LIO timeline.
    idx = np.searchsorted(sbg['t'], lio['t'])
    idx = np.clip(idx, 1, len(sbg['t']) - 1)
    left, right = idx - 1, idx
    take_left = np.abs(sbg['t'][left] - lio['t']) < np.abs(sbg['t'][right] - lio['t'])
    match = np.where(take_left, left, right)
    dt = np.abs(sbg['t'][match] - lio['t'])
    ok = dt <= args.max_dt

    P_lio = np.stack([lio['x'], lio['y'], lio['z']], axis=1)[ok]
    P_sbg = np.stack([sbg['x'][match], sbg['y'][match], sbg['z'][match]], axis=1)[ok]
    if len(P_lio) < 50:
        sys.exit(f'only {len(P_lio)} matched samples within {args.max_dt}s')

    step = np.linalg.norm(np.diff(P_sbg, axis=0), axis=1)
    tstep = np.diff(lio['t'][ok])
    speed = np.concatenate([[0.0], step / np.maximum(tstep, 1e-3)])
    moving = speed >= args.min_speed
    if moving.sum() < 50:
        print(f'warning: only {moving.sum()} moving samples, using all')
        moving[:] = True

    R_X, t_X = procrustes(P_lio[moving], P_sbg[moving])
    resid = P_sbg[moving] - (P_lio[moving] @ R_X.T + t_X)
    rms = np.sqrt((resid ** 2).sum(1).mean())

    Rs = []
    lio_rpy = np.stack([lio['roll'], lio['pitch'], lio['yaw']], axis=1)[ok][moving]
    sbg_rpy = np.stack([sbg['roll'][match], sbg['pitch'][match],
                        sbg['yaw'][match]], axis=1)[ok][moving]
    for (lr, lp, ly), (sr, sp, sy) in zip(lio_rpy, sbg_rpy):
        Rs.append(rpy_to_R(lr, lp, ly).T @ R_X.T @ rpy_to_R(sr, sp, sy))
    R_E = mean_rotation(np.array(Rs))

    spread = np.degrees([np.linalg.norm(R_to_rpy(R_E.T @ R)) for R in Rs])

    print(f'matched samples      : {len(P_lio)} (moving: {moving.sum()})')
    print(f'alignment T_map_odom : t = [{t_X[0]:.2f} {t_X[1]:.2f} {t_X[2]:.2f}] m')
    print(f'                       rpy = {np.degrees(R_to_rpy(R_X)).round(3)} deg')
    print(f'position fit RMS     : {rms:.3f} m')
    print(f'extrinsic E rotation : rpy = {np.degrees(R_to_rpy(R_E)).round(3)} deg')
    print(f'  per-sample spread  : median {np.median(spread):.2f} deg, '
          f'p90 {np.percentile(spread, 90):.2f} deg')
    print()
    print('# paste into config/demo.yaml')
    print('    extrinsic_rpy_deg: [{:.4f}, {:.4f}, {:.4f}]'.format(
        *np.degrees(R_to_rpy(R_E))))
    print('    extrinsic_xyz: [0.0, 0.0, 0.0]   # lever arm below GNSS noise')

    if rms > 5.0:
        print('\nWARNING: position fit RMS is large; the two tracks may not '
              'describe the same motion (check time alignment).')


if __name__ == '__main__':
    main()
