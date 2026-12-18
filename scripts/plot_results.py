#!/usr/bin/env python3
"""Generate the DEMO figures from the CSVs written by fusion_node.

Figures (Propuesta section 14):
  1_trajectory_xy   LIO raw / SBG raw / fused
  2_height_z        Z vs time, proving the solution is 3D
  3_yaw             yaw vs time
  4_map_odom        map->odom components vs time (accumulated drift correction)
  5_nis             NIS vs time with the chi2_6(0.99) threshold
  6_sigma           fused position +/-3 sigma, sigma_z highlighted

Usage: plot_results.py <csv_dir> <fig_dir>
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

NIS_THRESHOLD = 16.81


def load(path):
    if not Path(path).exists() or Path(path).stat().st_size < 2:
        return None
    # invalid_raise=False: a run stopped mid-write leaves a truncated final row,
    # which should cost one sample, not the whole figure set.
    d = np.genfromtxt(path, delimiter=',', names=True, invalid_raise=False)
    return d if d.size else None


def rel(t, t0):
    return t - t0


def main():
    csv_dir, fig_dir = Path(sys.argv[1]), Path(sys.argv[2])
    fig_dir.mkdir(parents=True, exist_ok=True)

    lio = load(csv_dir / 'lio.csv')
    sbg = load(csv_dir / 'sbg.csv')
    fus = load(csv_dir / 'fused.csv')
    nis = load(csv_dir / 'nis.csv')
    if fus is None:
        sys.exit('fused.csv empty - the filter never initialized')

    t0 = min(d['t'][0] for d in (lio, sbg, fus) if d is not None)

    # 1 - XY trajectory.
    #
    # The three tracks live in three different frames: the Ellipse-D publishes
    # UTM, the filter works in a map frame re-centred on the first fix, and
    # Leg-KILO works in its own odom frame. Plotting them on shared axes
    # compares nothing, so the global pair is drawn together (re-centred the
    # same way) and the local odometry gets its own panel.
    fig, ax = plt.subplots(1, 2, figsize=(14, 7))
    if sbg is not None:
        sx = sbg['x'] - sbg['x'][0]
        sy = sbg['y'] - sbg['y'][0]
        ax[0].plot(sx, sy, lw=2.5, alpha=.5, label='Ellipse-D (reference)')
    ax[0].plot(fus['x'], fus['y'], lw=1.2, label='SE(3) fusion')
    ax[0].set_title('Global frame: fusion vs Ellipse-D')
    ax[0].set_xlabel('east [m]')
    ax[0].set_ylabel('north [m]')

    if lio is not None:
        ax[1].plot(lio['x'] - lio['x'][0], lio['y'] - lio['y'][0], lw=1,
                   color='C2', label='Leg-KILO raw (odom frame)')
    ax[1].set_title('Local frame: Leg-KILO odometry')
    ax[1].set_xlabel('x [m]')
    ax[1].set_ylabel('y [m]')
    for a in ax:
        a.axis('equal')
        a.legend()
        a.grid(alpha=.3)
    plt.savefig(fig_dir / '1_trajectory_xy.png', dpi=140, bbox_inches='tight')
    plt.close()

    # 1b - global tracking error against the Ellipse-D reference.
    if sbg is not None:
        idx = np.clip(np.searchsorted(sbg['t'], fus['t']), 0, len(sbg['t']) - 1)
        ref = np.stack([sbg['x'][idx] - sbg['x'][0],
                        sbg['y'][idx] - sbg['y'][0],
                        sbg['z'][idx] - sbg['z'][0]], axis=1)
        got = np.stack([fus['x'], fus['y'], fus['z']], axis=1)
        err = np.linalg.norm(got - ref, axis=1)
        plt.figure(figsize=(11, 4))
        plt.semilogy(rel(fus['t'], t0), np.maximum(err, 1e-3), lw=1)
        plt.axhline(1.2, color='k', ls='--', label='GNSS noise floor (1.2 m)')
        plt.xlabel('t [s]')
        plt.ylabel('|fused - Ellipse-D| [m]')
        plt.title(f'Global tracking error (median {np.median(err):.2f} m)')
        plt.legend()
        plt.grid(alpha=.3, which='both')
        plt.savefig(fig_dir / '1b_tracking_error.png', dpi=140, bbox_inches='tight')
        plt.close()

    # 2 - height
    plt.figure(figsize=(11, 4))
    # All three referenced to their own first sample, so the comparison is of
    # height *change*, not of three unrelated datums.
    if lio is not None:
        plt.plot(rel(lio['t'], t0), lio['z'] - lio['z'][0], lw=1,
                 label='Leg-KILO z (local, drifts)')
    if sbg is not None:
        plt.plot(rel(sbg['t'], t0), sbg['z'] - sbg['z'][0], lw=2.5, alpha=.5,
                 label='Ellipse-D z (reference)')
    plt.plot(rel(fus['t'], t0), fus['z'], lw=1.2, label='fused z')
    plt.xlabel('t [s]')
    plt.ylabel('z [m]')
    plt.title('Height vs time - the solution is 3D, no Z=0 projection')
    plt.legend()
    plt.grid(alpha=.3)
    plt.savefig(fig_dir / '2_height_z.png', dpi=140, bbox_inches='tight')
    plt.close()

    # 3 - yaw
    plt.figure(figsize=(11, 4))
    for d, lbl in ((lio, 'Leg-KILO'), (sbg, 'Ellipse-D'), (fus, 'fused')):
        if d is not None:
            plt.plot(rel(d['t'], t0), np.degrees(np.unwrap(d['yaw'])), lw=1, label=lbl)
    plt.xlabel('t [s]')
    plt.ylabel('yaw [deg]')
    plt.title('Yaw vs time')
    plt.legend()
    plt.grid(alpha=.3)
    plt.savefig(fig_dir / '3_yaw.png', dpi=140, bbox_inches='tight')
    plt.close()

    # 4 - map->odom correction
    fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    t = rel(fus['t'], t0)
    for c in 'xyz':
        ax[0].plot(t, fus['mo_' + c], lw=1, label=f'mo_{c}')
    for c in ('roll', 'pitch', 'yaw'):
        ax[1].plot(t, np.degrees(fus['mo_' + c]), lw=1, label=f'mo_{c}')
    ax[0].set_ylabel('translation [m]')
    ax[1].set_ylabel('rotation [deg]')
    ax[1].set_xlabel('t [s]')
    ax[0].set_title('map -> odom: accumulated correction of LIO drift')
    for a in ax:
        a.legend()
        a.grid(alpha=.3)
    plt.savefig(fig_dir / '4_map_odom.png', dpi=140, bbox_inches='tight')
    plt.close()

    # 5 - NIS
    if nis is not None:
        plt.figure(figsize=(11, 4))
        tn = rel(np.atleast_1d(nis['t']), t0)
        acc = np.atleast_1d(nis['accepted']).astype(bool)
        v = np.atleast_1d(nis['nis'])
        plt.scatter(tn[acc], v[acc], s=3, label='accepted')
        plt.scatter(tn[~acc], v[~acc], s=6, color='crimson', label='gated out')
        plt.axhline(NIS_THRESHOLD, color='k', ls='--', label='chi2_6(0.99) = 16.81')
        plt.yscale('log')
        plt.xlabel('t [s]')
        plt.ylabel('NIS')
        plt.title(f'SBG update NIS  ({acc.sum()} accepted / {(~acc).sum()} gated)')
        plt.legend()
        plt.grid(alpha=.3)
        plt.savefig(fig_dir / '5_nis.png', dpi=140, bbox_inches='tight')
        plt.close()

    # 6 - covariance envelope
    fig, ax = plt.subplots(3, 1, figsize=(11, 7), sharex=True)
    for i, c in enumerate('xyz'):
        s = fus['s' + c]
        ax[i].plot(t, fus[c], lw=1, color='C0', label=c)
        ax[i].fill_between(t, fus[c] - 3 * s, fus[c] + 3 * s, alpha=.3, color='C0',
                           label='+/-3 sigma')
        ax[i].set_ylabel(f'{c} [m]')
        ax[i].legend(loc='upper right')
        ax[i].grid(alpha=.3)
    ax[2].set_xlabel('t [s]')
    ax[0].set_title('Fused position with +/-3 sigma (note sigma_z)')
    plt.savefig(fig_dir / '6_sigma.png', dpi=140, bbox_inches='tight')
    plt.close()

    print(f'figures written to {fig_dir}')
    if nis is not None:
        acc = np.atleast_1d(nis['accepted']).astype(bool)
        print(f'SBG updates: {acc.sum()} accepted, {(~acc).sum()} gated')
    print(f'fused samples: {fus["t"].size}, duration {t[-1]:.1f} s')
    print(f'final sigma: x={fus["sx"][-1]:.3f} y={fus["sy"][-1]:.3f} z={fus["sz"][-1]:.3f} m')


if __name__ == '__main__':
    main()
