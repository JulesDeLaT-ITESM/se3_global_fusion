#!/usr/bin/env python3
"""Compare a ROS fault run with its clean control, retaining diagnostic evidence."""
import argparse
import json
from pathlib import Path
import numpy as np
from switch_metric import derivatives
from scipy.spatial.transform import Rotation



def maximum(values):
    return float(np.max(values)) if len(values) else None


def recovery_metrics(run, clean, start, end, compare_internal):
    """Measure corrections at the SAME guarded-LIO pose, never raw vehicle travel.

    Keep source-stamp gaps, flagged snaps, XY/Z drift and wall gaps separate.
    No changes to eval_fusion.metrics or the offline objective.
    """
    if not (run / 'recovery.csv').exists() or not (clean / 'recovery.csv').exists():
        return {'failed_measurement': 'missing synchronized recovery.csv'}
    def load(path):
        return np.atleast_1d(np.genfromtxt(path, delimiter=',', names=True, dtype=None, encoding='utf-8'))
    def xyz(rows, prefix):
        return np.column_stack([rows[prefix + '_' + k] for k in 'xyz']).astype(float)
    def rot(rows, prefix):
        return Rotation.from_quat(np.column_stack([rows[prefix + '_' + k] for k in ('qx', 'qy', 'qz', 'qw')]))
    f, c = load(run / 'recovery.csv'), load(clean / 'recovery.csv')
    if len(f) < 3 or len(c) < 3:
        return {'failed_measurement': 'insufficient synchronized samples'}
    numeric = [k for k in f.dtype.names if f[k].dtype.kind in 'iuf']
    if not all(np.isfinite(f[k]).all() for k in numeric) or not np.all(np.diff(f['t']) > 0):
        return {'failed_measurement': 'nonfinite or unordered synchronized samples'}
    dt = np.diff(f['t'])
    p, local = xyz(f, 'published'), xyz(f, 'lio')
    alignment = rot(f, 'alignment')
    # c_i = translation(O_i L_i) - translation(O_(i-1) L_i)
    predicted = alignment[:-1].apply(local[1:]) + xyz(f, 'alignment')[:-1]
    correction = p[1:] - predicted
    velocity = correction / dt[:, None]
    snaps = np.diff(f['reanchor_count']) > 0
    previous_velocity = np.vstack([np.zeros(3), velocity[:-1]])
    previous_velocity[np.r_[False, snaps[:-1]]] = 0  # explicit reset is flagged, not acceleration
    accel = np.linalg.norm(velocity - previous_velocity, axis=1) / dt
    nominal = (dt <= .15) & ~snaps
    ordinary = ~snaps
    gaps = dt > .15
    angular = (rot(f, 'published')[:-1].inv() * rot(f, 'published')[1:]).magnitude()
    correction_angular = (alignment[:-1].inv() * alignment[1:]).magnitude()
    result = {
        'samples': len(f), 'stamp_range': [float(f['t'][0]), float(f['t'][-1])],
        'correction_step_max_m': maximum(np.linalg.norm(correction[ordinary], axis=1)),
        'nominal_correction_step_max_m': maximum(np.linalg.norm(correction[nominal], axis=1)),
        'nominal_correction_speed_max_mps': maximum(np.linalg.norm(velocity[nominal], axis=1)),
        'nominal_correction_accel_max_mps2': maximum(accel[nominal]),
        'resumed_correction_step_max_m': maximum(np.linalg.norm(correction[gaps & ordinary], axis=1)),
        'raw_pose_step_max_m': maximum(np.linalg.norm(np.diff(p, axis=0), axis=1)),
        'angular_step_max_rad': maximum(angular),
        'alignment_angular_step_max_rad': maximum(correction_angular),
        'lag_peak_m': maximum(f['lag_norm_m']), 'lag_end_m': float(f['lag_norm_m'][-1]),
        'reanchor_count': int(f['reanchor_count'][-1]),
        'excluded_flagged_snaps': [
            {'t': float(f['t'][i+1]), 'correction_m': float(np.linalg.norm(correction[i])),
             'reported_jump_m': float(f['reanchor_jump_m'][i+1]),
             'qualification_s': float(f['qualification_s'][i+1]),
             'reason': str(f['reanchor_reason'][i+1])} for i in np.flatnonzero(snaps)],
    }
    common = (f['t'] >= c['t'][0]) & (f['t'] <= c['t'][-1])
    pre = common & (f['t'] >= start-5) & (f['t'] < start)
    errors = {}
    for prefix in ('published', 'internal'):
        cp = np.column_stack([np.interp(f['t'], c['t'], c[prefix+'_'+k]) for k in 'xyz'])
        delta = xyz(f, prefix)-cp
        if pre.any():
            delta -= np.median(delta[pre], axis=0)  # fixed map-origin offset only
        errors[prefix] = delta
        xy, z = np.linalg.norm(delta[:, :2], axis=1), np.abs(delta[:, 2])
        outage = common & (f['t'] >= start) & (f['t'] <= end)
        result[prefix + '_drift'] = {
            'reference': 'matched clean; pre-fault median offset removed',
            'prefault_reference_available': bool(pre.any()),
            'xy_peak_m': maximum(xy[common]), 'z_peak_m': maximum(z[common]),
            'xy_end_m': float(xy[common][-1]) if common.any() else None,
            'z_end_m': float(z[common][-1]) if common.any() else None,
            'outage_xy_peak_m': maximum(xy[outage]), 'outage_z_peak_m': maximum(z[outage]),
            'outage_xy_end_m': float(xy[outage][-1]) if outage.any() else None,
            'outage_z_end_m': float(z[outage][-1]) if outage.any() else None,
        }
        recovered = None
        if pre.any():
            for i in np.flatnonzero(common & (f['t'] >= end)):
                j = np.searchsorted(f['t'], f['t'][i]+2)
                if j >= len(f) or not common[j]:
                    break
                if (np.all(np.diff(f['t'][i:j+1]) <= .15) and
                        np.all(np.linalg.norm(delta[i:j+1], axis=1) <= .5)):
                    recovered = float(f['t'][i]-end)
                    break
        result[prefix + '_position_recovery_s'] = recovered
        result[prefix + '_position_recovery_censored'] = recovered is None
    result['gaps'] = [
        {'from_t': float(f['t'][i]), 'to_t': float(f['t'][i+1]), 'duration_s': float(dt[i]),
         'missing_output_travel_m': float(np.linalg.norm(p[i+1]-p[i])),
         'correction_at_resume_m': float(np.linalg.norm(correction[i])),
         'flagged_snap': bool(snaps[i]),
         'published_drift_before_xyz_m': errors['published'][i].tolist(),
         'published_drift_after_xyz_m': errors['published'][i+1].tolist(),
         'internal_drift_after_xyz_m': errors['internal'][i+1].tolist()}
        for i in np.flatnonzero(gaps)]
    # Transport evidence: match actual received TF and odometry by source stamp.
    if (run / 'tf.csv').exists():
        tf, output = load(run / 'tf.csv'), load(run / 'output.csv')
        ti = {round(float(t), 6): i for i, t in enumerate(tf['t'])}
        oi = {round(float(t), 6): i for i, t in enumerate(output['t'])}
        matches = [(i, ti[key], oi[key]) for i, t in enumerate(f['stamp'])
                   if (key := round(float(t), 6)) in ti and key in oi]
        result['tf_pose_matched_samples'] = len(matches)
        result['tf_pose_unmatched_samples'] = len(f)-len(matches)
        if matches:
            fi, tj, oj = np.array(matches).T
            tf_rotation = Rotation.from_quat(np.column_stack([tf[k][tj] for k in ('qx','qy','qz','qw')]))
            tf_position = np.column_stack([tf[k][tj] for k in 'xyz'])
            output_position = np.column_stack([output[k][oj] for k in 'xyz'])
            output_rotation = Rotation.from_quat(np.column_stack([output[k][oj] for k in ('qx','qy','qz','qw')]))
            closure = tf_rotation.apply(xyz(f, 'raw_lio')[fi]) + tf_position - output_position
            result['tf_pose_closure_max_m'] = maximum(np.linalg.norm(closure, axis=1))
            result['tf_pose_closure_max_rad'] = maximum((output_rotation.inv()*tf_rotation*rot(f, 'raw_lio')[fi]).magnitude())
    if compare_internal:
        other = load(compare_internal / 'recovery.csv')
        _, i, j = np.intersect1d(f['stamp'], other['stamp'], return_indices=True)
        keys = ['internal_'+k for k in ('x','y','z','qw','qx','qy','qz')] + ['bias_'+k for k in 'xyz'] + ['p'+str(a)+str(b) for a in range(9) for b in range(9)]
        result['internal_comparison'] = {
            'run': str(compare_internal), 'matched_samples': len(i),
            'unmatched_samples': len(f)+len(other)-2*len(i),
            'max_abs_state_covariance_difference': maximum(np.abs(np.column_stack([f[k][i]-other[k][j] for k in keys])).ravel()),
        }
    return result


def evaluate(run, clean, correction_guard=False, compare_internal=None):
    info = json.loads((run / 'run.json').read_text())
    clean_info = json.loads((clean / 'run.json').read_text())
    f = np.genfromtxt(run / 'output.csv', delimiter=',', names=True)
    c = np.genfromtxt(clean / 'output.csv', delimiter=',', names=True)
    if (f.size < 5 or c.size < 5 or info['first'] is None or
            not info.get('complete', False) or not clean_info.get('complete', False)):
        return {'scenario': info['scenario'], 'failed_measurement': 'incomplete run/control or insufficient output',
                'peak_rss_kib': info['peak_rss_kib']}
    # Global ROS output preserves the LIO sensor stamp; diagnostics use epoch.
    f['t'] += info.get('lio_time_offset', 1786648950.998096)
    c['t'] += clean_info.get('lio_time_offset', 1786648950.998096)
    start = info['first'] + info['fault_start']
    end = info['first'] + info['fault_end']
    if info.get('injected_first'):
        duration = end - start
        start = min(info['injected_first'].values())
        end = start + duration
    xyz = np.column_stack([f[k] for k in 'xyz'])
    finite = bool(np.isfinite(np.column_stack([f[k] for k in f.dtype.names])).all())
    if 'finite_message' in f.dtype.names:
        finite = finite and bool(np.all(f['finite_message'] == 1))
    monotonic = bool(np.all(np.diff(f['t']) > 0))
    result = {'scenario': info['scenario'], 'complete': info.get('complete', False), 'samples': len(f), 'finite': finite,
              'strictly_increasing': monotonic, 'peak_rss_kib': info['peak_rss_kib'],
              'max_arrival_gap_s': float(np.max(np.diff(f['arrival']))),
              'max_stamp_gap_s': float(np.max(np.diff(f['t']))),
              'end_coverage_s': float(info['latest'] - f['t'][-1])}
    if finite and monotonic:
        mask = (f['t'] >= c['t'][0]) & (f['t'] <= c['t'][-1])
        t, p = f['t'][mask], xyz[mask]
        result['scored_window_relative_s'] = [float(t[0]-info['first']), float(t[-1]-info['first'])]
        cp = np.column_stack([np.interp(t, c['t'], c[k]) for k in 'xyz'])
        # Time to stay within 0.5 m of the pre-fault clean-relative position
        # for two seconds; report separately from diagnostic recovery.
        cp_all = np.column_stack([np.interp(f['t'], c['t'], c[k]) for k in 'xyz'])
        delta = xyz - cp_all
        pre = (f['t'] >= start-5) & (f['t'] < start)
        if pre.any():
            delta -= np.median(delta[pre], axis=0)
            error = np.linalg.norm(delta, axis=1)
            result['position_recovery_s'] = None
            for i in np.flatnonzero((f['t'] >= end) & (f['t'] <= c['t'][-1]-2)):
                window = (f['t'] >= f['t'][i]) & (f['t'] <= f['t'][i]+2)
                if np.count_nonzero(window) >= 10 and np.all(error[window] <= .5):
                    result['position_recovery_s'] = float(f['t'][i]-end)
                    break
        # Different map origins produce a constant offset; derivatives remove it.
        for name, poses in [('fault', p), ('clean', cp), ('excess', p-cp)]:
            d = derivatives(t, poses)
            for key in ['step', 'accel']:
                result[name + '_' + key + '_max'] = float(max(d[key][1]))
            if name == 'excess':
                contiguous = np.diff(t) <= .15  # nominal 10 Hz sensor stamps
                result['contiguous_excess_step_max'] = maximum(d['step'][1][contiguous])
                result['contiguous_excess_accel_max'] = maximum(d['accel'][1][contiguous[:-1] & contiguous[1:]])
    diagnostics = [json.loads(line) for line in (run / 'diagnostics.jsonl').read_text().splitlines()]
    # Player /clock advances while seeking, then rewinds at first delivery.
    # Exclude that pre-delivery epoch; it is not an injected fault.
    diagnostics = [d for d in diagnostics if d['arrival'] >= f['arrival'][0]]
    before = [d for d in diagnostics if start-5 <= d['t'] < start]
    events = [(d['t'], s['level'], s['message'], s['values']) for d in diagnostics
              for s in d['status'] if s['name'].startswith('se3_global_fusion')]
    baseline_diag = [json.loads(line) for line in (clean / 'diagnostics.jsonl').read_text().splitlines()]
    baseline_diag = [d for d in baseline_diag if d['arrival'] >= c['arrival'][0]]
    def differs(e):
        if not baseline_diag: return e[1] > 0
        d = min(baseline_diag, key=lambda d: abs(d['t'] - e[0]))
        return e[1] > 0 and all(e[1] > s['level'] or e[2] != s['message'] for s in d['status'])
    expected = {
        'lio_restart': ('frame reset',),
        'lio1': ('LIO stale', 'LIO gap'), 'lio5': ('LIO stale', 'LIO gap'),
        'time_jump': ('timestamp in future', 'out-of-order LIO', 'LIO stale', 'LIO gap'),
        'duplicates': ('duplicate', 'out-of-order'),
        'out_of_order': ('duplicate', 'out-of-order'),
        'gnss30': ('GNSS stale', 'no position fix', 'uncertainty'),
        'gnss120': ('GNSS stale', 'no position fix', 'uncertainty'),
        'gnss_jump': ('innovation', 'gated'),
        'ins_restart': ('INS heading unavailable', 'INS pose unavailable', 'innovation', 'gated'),
        'heading_loss': ('INS heading unavailable',),
        'all_stale': ('LIO stale', 'LIO gap'),
    }.get(info['scenario'], ())
    # A newly added nominal warning is not detection of an unrelated fault.
    faults = [e for e in events if start <= e[0] <= end+2 and differs(e)
              and any(reason in e[2] for reason in expected)]
    result['prefault_levels'] = sorted({s['level'] for d in before for s in d['status']})
    result['diagnostic_detection_s'] = float(faults[0][0]-start) if faults else None
    result['diagnostic_level'] = faults[0][1] if faults else None
    result['diagnostic_message'] = faults[0][2] if faults else None
    # A WARN already present in the clean run is not evidence of fault detection.
    result['diagnostic_evidence'] = [{'dt': round(t-start, 3), 'level': level, 'message': message}
                                   for t, level, message, values in events if start-2 <= t <= end+5]
    recovery_start = max(end, faults[0][0]) if faults else end
    recovered = []
    for e in events:
        if e[0] <= recovery_start or differs(e):
            continue
        window = [x for x in events if e[0] <= x[0] <= e[0]+2.2]
        if len(window) >= 2 and window[-1][0]-e[0] >= .8 and all(not differs(x) for x in window):
            recovered.append(e)
            break
    result['diagnostic_recovery_s'] = float(recovered[0][0]-end) if recovered else None
    # Keep source health independent of the publication's convergence warning.
    def source_differs(e):
        level = float(e[3].get('source_level', e[1]))
        message = e[3].get('source_message', e[2])
        if not baseline_diag:
            return level > 0
        d = min(baseline_diag, key=lambda d: abs(d['t'] - e[0]))
        return level > 0 and all(level > float(s['values'].get('source_level', s['level'])) or
                                message != s['values'].get('source_message', s['message'])
                                for s in d['status'])
    result['source_recovery_s'] = None
    for e in events:
        if e[0] <= recovery_start or source_differs(e):
            continue
        window = [x for x in events if e[0] <= x[0] <= e[0]+2.2]
        if len(window) >= 2 and window[-1][0]-e[0] >= .8 and all(not source_differs(x) for x in window):
            result['source_recovery_s'] = float(e[0]-end)
            break
    result['false_healthy_while_converging'] = sum(
        e[1] == 0 and (e[3].get('mode') == 'converging' or float(e[3].get('lag_norm_m', 0)) > .5)
        for e in events if e[3].get('mode') != 'disabled')

    if correction_guard:
        result['correction_guard'] = recovery_metrics(run, clean, start, end, compare_internal)
    return result


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run', type=Path)
    ap.add_argument('clean', type=Path)
    ap.add_argument('--correction-guard', action='store_true')
    ap.add_argument('--compare-internal', type=Path, help='same-input OFF profile for estimator invariance')
    args = ap.parse_args()
    result = evaluate(args.run, args.clean, args.correction_guard, args.compare_internal)
    (args.run / 'metrics.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'diagnostic_evidence'}, indent=2))
