#!/usr/bin/env python3
"""Deterministic INS/GNSS switching case; writes a NEW directory, never source data.

python3 scripts/make_switch_case.py /tmp/pass5/synthetic [--seed 5]
Control replay: original cedes_semisynth, without --ins. Switch replay: output
folder with --ins <output>/ins.csv. events.json timestamps are absolute seconds.
INS attitude follows reference horizontal velocity (roll/pitch zero): synthetic,
not an independent attitude truth. Availability also tests INS heading loss.
"""
import argparse
import json
from pathlib import Path
import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('output', type=Path)
    ap.add_argument('--source', type=Path, default=Path(__file__).resolve().parents[1] /
                    'deliverables/csv/cedes_semisynth')
    ap.add_argument('--seed', type=int, default=5)
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    g = np.genfromtxt(args.source / 'gnss.csv', delimiter=',', names=True)
    ref = np.genfromtxt(args.source / 'truth.csv', delimiter=',', names=True)
    t0 = g['t'][0]
    t = np.arange(max(t0, ref['t'][0]), min(g['t'][-1], ref['t'][-1]), 0.11)
    rel = t - t0
    rng = np.random.default_rng(args.seed)
    xyz = np.column_stack([np.interp(t, ref['t'], ref[k]) for k in 'xyz'])
    walk = np.cumsum(rng.normal(0, 0.008*np.sqrt(.11), xyz.shape), axis=0)
    xyz_ins = xyz + np.array([.65, -.4, .3]) + walk + rng.normal(0, .035, xyz.shape)
    # A centred derivative belongs to the generated sensor, not to the causal filter.
    vx, vy = np.gradient(xyz[:, 0], t), np.gradient(xyz[:, 1], t)
    yaw = np.arctan2(vy, vx)
    for i in range(1, len(t)):
        if np.hypot(vx[i], vy[i]) < .5:
            yaw[i] = yaw[i-1]
    yaw += rng.normal(0, np.deg2rad(.4), len(t))
    available = ((rel >= 45) & (rel < 125)) | ((rel >= 155) & (rel < 265)) | (rel >= 305)
    heading = available & ~((rel >= 210) & (rel < 225))
    rows = np.column_stack([t+.015, t, xyz_ins, np.zeros((len(t), 2)), yaw,
                            np.full((len(t), 3), .12),
                            np.full((len(t), 3), np.deg2rad(1)),
                            np.where(available, 4, 1), available, available, heading])
    np.savetxt(args.output / 'ins.csv', rows, delimiter=',', fmt='%.9f', comments='',
               header='t,t_hdr,x,y,z,roll,pitch,yaw,sx,sy,sz,sroll,spitch,syaw,mode,pos_valid,att_valid,hdg_valid')
    gr = g['t'] - t0
    for a, b in [(100, 145), (250, 285)]:
        g['pos_valid'][(gr >= a) & (gr < b)] = 0
    # Fix-quality change: noisier reported uncertainty, with a small offset change.
    degraded = (gr >= 330) & (gr < 355)
    g['mode'][degraded] = 1
    for k in ('ax', 'ay', 'az'):
        g[k][degraded] *= 3
    g['x'][degraded] += .5
    np.savetxt(args.output / 'gnss.csv', np.column_stack([g[k] for k in g.dtype.names]),
               delimiter=',', fmt='%.9f', comments='', header=','.join(g.dtype.names))
    vel = np.genfromtxt(args.source / 'gpsvel.csv', delimiter=',', names=True)
    vr = vel['t'] - t0
    vel = vel[~(((vr >= 100) & (vr < 145)) | ((vr >= 250) & (vr < 285)))]
    np.savetxt(args.output / 'gpsvel.csv', np.column_stack([vel[k] for k in vel.dtype.names]),
               delimiter=',', fmt='%.9f', comments='', header=','.join(vel.dtype.names))
    for name in ('lio.csv', 'truth.csv'):
        (args.output / name).symlink_to((args.source / name).resolve())
    events = [(45, 'INS onset'), (100, 'GNSS loss'), (125, 'INS loss in GNSS outage'),
              (145, 'GNSS return'), (155, 'INS return'), (210, 'INS heading loss'),
              (225, 'INS heading return'), (250, 'GNSS loss'), (265, 'INS loss'),
              (285, 'GNSS return'), (305, 'INS return'),
              (330, 'GNSS fix degradation'), (355, 'GNSS fix recovery')]
    (args.output / 'events.json').write_text(json.dumps(
        [{'t': float(t0+s), 'event': label} for s, label in events], indent=2)+'\n')
    print(f'{len(t)} INS samples; seed {args.seed}; {args.output}')


if __name__ == '__main__':
    main()
