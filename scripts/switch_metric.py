#!/usr/bin/env python3
"""Compare ±5 s event windows in switched and matched no-switch fused CSVs.

switch_metric.py SWITCH/fused.csv CONTROL/fused.csv --events events.json
or --ins-events ins.csv (derive real pose/heading validity changes and gaps).
Raw steps include vehicle motion. 'excess' metrics differentiate the difference
between switched and control trajectories, isolating the switching disturbance.
Derivatives use actual sample intervals and midpoint times; no resampling/smoothing.
"""
import argparse
import json
import numpy as np


def ins_events(path):
    a = np.genfromtxt(path, delimiter=',', names=True)
    pose = (a['mode'] >= 4) & (a['pos_valid'] != 0) & (a['att_valid'] != 0) & (a['hdg_valid'] != 0)
    heading = a['hdg_valid'] != 0
    result = []
    for i in range(1, len(a)):
        if pose[i] != pose[i-1] or heading[i] != heading[i-1]:
            result.append({'t': float(a['t'][i]), 'event': f'INS pose={int(pose[i])} heading={int(heading[i])}'})
        elif pose[i] and a['t'][i] - a['t'][i-1] > 1:
            result.extend([{'t': float(a['t'][i-1]+1), 'event': 'INS gap'},
                           {'t': float(a['t'][i]), 'event': 'INS return'}])
    return result


def derivatives(t, p):
    """A quadratic trajectory has constant acceleration on irregular samples.

    >>> t = np.array([0., .1, .25, .5, .8, 1.2])
    >>> p = np.column_stack((t*t, np.zeros((len(t), 2))))
    >>> bool(np.allclose(derivatives(t, p)['accel'][1], 2))
    True
    >>> bool(np.max(derivatives(t, p)['jerk'][1]) < 1e-10)
    True
    """
    if len(t) < 5 or not np.isfinite(p).all() or not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError('Need at least five finite samples with strictly increasing timestamps')
    dt = np.diff(t)
    step = np.linalg.norm(np.diff(p, axis=0), axis=1)
    v = np.diff(p, axis=0) / dt[:, None]
    tv = t[:-1] + dt/2
    acc = np.diff(v, axis=0) / np.diff(tv)[:, None]
    ta = tv[:-1] + np.diff(tv)/2
    jerk = np.diff(acc, axis=0) / np.diff(ta)[:, None]
    tj = ta[:-1] + np.diff(ta)/2
    return {'step': (tv, step), 'accel': (ta, np.linalg.norm(acc, axis=1)),
            'jerk': (tj, np.linalg.norm(jerk, axis=1))}


def evaluate(switched, control, events, window=5):
    f = np.genfromtxt(switched, delimiter=',', names=True)
    c = np.genfromtxt(control, delimiter=',', names=True)
    f = f[(f['t'] >= c['t'][0]) & (f['t'] <= c['t'][-1])]
    t = f['t']
    p = np.column_stack([f[k] for k in 'xyz'])
    cp = np.column_stack([np.interp(t, c['t'], c[k]) for k in 'xyz'])
    series = {'switch': derivatives(t, p), 'control': derivatives(t, cp),
              'excess': derivatives(t, p-cp)}
    rows, excluded = [], []
    for event in events:
        te = event['t']
        if te-window < t[0] or te+window > t[-1]:
            excluded.append(dict(event, reason='incomplete event window'))
            continue
        row = dict(event)
        for label, data in series.items():
            row[label] = {}
            for key, (ts, values) in data.items():
                mask = np.abs(ts-te) <= window
                if not mask.any():
                    raise ValueError(f'No {key} samples at event {te}')
                row[label][key] = float(values[mask].max())
        rows.append(row)
    if not rows:
        raise ValueError('No switch events')
    summary = {label: {key: {'p50': float(np.median([r[label][key] for r in rows])),
                             'max': max(r[label][key] for r in rows)}
                       for key in ('step', 'accel', 'jerk')}
               for label in series}
    return {'window_s': window, 'events': rows, 'excluded': excluded, 'summary': summary}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('switched')
    ap.add_argument('control')
    group = ap.add_mutually_exclusive_group(required=True)
    group.add_argument('--events')
    group.add_argument('--ins-events')
    ap.add_argument('--window', type=float, default=5)
    args = ap.parse_args()
    events = json.load(open(args.events)) if args.events else ins_events(args.ins_events)
    print(json.dumps(evaluate(args.switched, args.control, events, args.window), indent=2))


if __name__ == '__main__':
    main()
