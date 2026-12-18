#!/usr/bin/env python3
"""The optimization objective: one full replay plus 60 s GNSS outages, per dataset.

  objective.py [--json] [--keep DIR] -- [offline_filter options...]

Each dataset is a directory of lio.csv, gnss.csv, gpsvel.csv (and, for
semi-synthetic sets, truth.csv as the reference). The offline replay runs the
node's own FusionCore, ~0.3 s per full Porsche pass. Prints a table and a
single score:

  score = mean over datasets of
          err_xy_p90 + 0.5 * mean(outage_xy_max) + 0.1 * accel_p99 + 0.2 * yaw_std_deg

Lower is better. In-sample error against the fixes the filter consumes is
already below their own noise, so it is weighted least; outages (open-loop on
the LIO) and smoothness (a vehicle feels jumps) are what matter on the car.
Datasets and outage windows live in DATASETS below.
"""
import json
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_fusion import metrics  # noqa: E402

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.environ.get('OFFLINE_FILTER', os.path.expanduser('~/build_se3/offline_filter'))
CSV = os.path.join(PKG, 'deliverables', 'csv')

# name -> (directory, outage start times in s from the first fix, extra args)
DATASETS = {
    # Full Porsche bag (Monterrey, 61.9 km highway/urban, 3987 s), lossless
    # Leg-KILO C config, logged by fusion_node itself (TM map, convergence applied).
    'porsche': (os.path.join(CSV, 'porsche_full'), [500, 1200, 2000, 2800, 3500], []),
    # Cedes (other vehicle, urban, 424 s): real LIO, GNSS simulated from the
    # Novatel RTK/INS reference + DGPS-like noise; scored against the reference.
    'cedes_semisynth': (os.path.join(CSV, 'cedes_semisynth'), [100, 250], []),
}
OUTAGE_S = 60.0


def run(ds_dir, out, args, drop=None):
    cmd = [BIN, ds_dir, '--out', out] + args
    if drop:
        cmd += ['--drop-start', str(drop), '--drop-end', str(drop + OUTAGE_S)]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)


def evaluate(args, keep=None):
    results = {}
    for name, (ds, drops, extra) in DATASETS.items():
        if not os.path.isdir(ds):
            continue
        truth = os.path.join(ds, 'truth.csv')
        truth = truth if os.path.exists(truth) else None
        g, v = os.path.join(ds, 'gnss.csv'), os.path.join(ds, 'gpsvel.csv')
        with tempfile.TemporaryDirectory() as tmp:
            base = keep or tmp
            full = os.path.join(base, name + '_full')
            os.makedirs(full, exist_ok=True)
            run(ds, full, extra + args)
            r = metrics(full, g, v, truth_csv=truth)
            outs = []
            for d in drops:
                od = os.path.join(base, f'{name}_drop{d}')
                os.makedirs(od, exist_ok=True)
                run(ds, od, extra + args, d)
                outs.append(metrics(od, g, v, (d, d + OUTAGE_S), truth_csv=truth)['outage_xy_max'])
            r['outage_xy_max'] = outs
            r['outage_mean'] = sum(outs) / len(outs)
            r['score'] = (r['err_xy_p90'] + 0.5 * r['outage_mean'] + 0.1 * r['accel_p99']
                          + 0.2 * r['yaw_std_deg'])
        results[name] = r
    results['score'] = sum(r['score'] for r in results.values()) / max(1, len(results))
    return results


def main():
    argv = sys.argv[1:]
    as_json = '--json' in argv
    keep = argv[argv.index('--keep') + 1] if '--keep' in argv else None
    args = argv[argv.index('--') + 1:] if '--' in argv else []
    res = evaluate(args, keep)
    if as_json:
        print(json.dumps(res))
        return
    for name, r in res.items():
        if name == 'score':
            continue
        print(f"{name:16s} err p50/p90 {r['err_xy_med']:.2f}/{r['err_xy_p90']:.2f} m  "
              f"yaw std {r['yaw_std_deg']:.2f} deg  accel p99 {r['accel_p99']:.1f}  "
              f"outages {' '.join(f'{x:.1f}' for x in r['outage_xy_max'])} m  -> {r['score']:.3f}")
    print(f"score {res['score']:.3f}")


if __name__ == '__main__':
    main()
