#!/usr/bin/env python3
"""One real ROS fusion fault run; bag SBG topics remapped through this relay.

LIO comes from the lossless static-start CSV, paced by UNMODIFIED fixes even
when GNSS is suppressed. No bag copy, only small output/diagnostic/RSS logs.
Source ros_env.sh. Run clean first, then individual scenarios into fresh dirs.
"""
import argparse
import copy
import csv
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time


ROOT = Path(__file__).resolve().parents[1]
# Recorded inputs are not part of this repository: point these at your own bag
# (GNSS/INS topics), a lossless LIO CSV of the same drive and its sensor-clock
# to epoch offset (see estimate_time_offset.py).
BAG = os.environ.get('SE3_FAULT_BAG', '')
LIO = os.environ.get('SE3_FAULT_LIO_CSV', '')
OFFSET = float(os.environ.get('SE3_FAULT_LIO_OFFSET', '1786648950.998096'))
SCENARIOS = ['clean', 'gnss30', 'gnss120', 'gnss_jump', 'ins_restart',
             'heading_loss', 'lio1', 'lio5', 'lio_restart', 'time_jump',
             'duplicates', 'out_of_order', 'all_stale']


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def set_stamp(m, t):
    ns = round(t * 1e9)
    m.header.stamp.sec, m.header.stamp.nanosec = divmod(ns, 10**9)


def Relay(args):
    """Load ROS only when constructing a relay; CLI parsing stays stdlib-only."""
    import numpy as np
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import Odometry
    from diagnostic_msgs.msg import DiagnosticArray
    from tf2_msgs.msg import TFMessage
    from sbg_driver.msg import SbgGpsPos, SbgGpsVel, SbgEkfNav, SbgEkfQuat
    from scipy.spatial.transform import Rotation

    class FaultRelay(Node):
        def __init__(self, args):
            super().__init__('pass6_fault_relay', cli_args=getattr(args, 'relay_ros_args', None))
            self.args = args
            self.first = None
            self.latest = 0
            self.i = None
            self.origin = None
            self.previous = {}
            self.counts = {}
            self.injected_first = {}
            self.fault_end = args.fault_at + {'gnss30': 30, 'gnss120': 120, 'gnss_jump': 1, 'lio_restart': 0, 'ins_restart': 2 + args.ins_bias_duration_s,
                                   'lio1': 1, 'lio5': 5, 'heading_loss': 3, 'all_stale': 10}.get(args.scenario, 10)
            self.data = np.genfromtxt(LIO, delimiter=',', names=True, invalid_raise=False)
            self.data = self.data[np.isfinite(self.data['qz'])]
            self.due = self.data['timestamp'] + OFFSET - .06
            self.files = []
            self.output = self.writer('output.csv', ['t', 'arrival', 'x', 'y', 'z', 'qw', 'qx', 'qy', 'qz', 'finite_message'])
            self.tf_output = self.writer('tf.csv', ['t', 'arrival', 'x', 'y', 'z', 'qw', 'qx', 'qy', 'qz'])
            self.availability = self.writer('availability.csv', ['t', 'kind', 'heading_valid', 'position_valid', 'mode'])
            self.last_availability = {}
            self.diag = (args.output / 'diagnostics.jsonl').open('w', buffering=1)
            self.files.append(self.diag)
            q = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
            self.lio_pub = self.create_publisher(Odometry, '/lio/odometry', q)
            self.pubs = {}
            self.sensor_subs = []
            sensors = [('gps_pos', SbgGpsPos), ('gps_vel', SbgGpsVel)]
            if args.ins:
                sensors += [('ekf_nav', SbgEkfNav), ('ekf_quat', SbgEkfQuat)]
            for name, typ in sensors:
                self.pubs[name] = self.create_publisher(typ, '/sbg/' + name, q)
                self.sensor_subs.append(self.create_subscription(typ, '/pass6/input/' + name,
                                         lambda m, k=name: self.sensor(k, m), q))
            self.create_subscription(Odometry, '/localization/odometry_global', self.on_output, q)
            self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diag, q)
            self.create_subscription(TFMessage, '/tf', self.on_tf, q)

        def stop_inputs(self):
            for subscription in self.sensor_subs:
                self.destroy_subscription(subscription)
            self.sensor_subs.clear()

        def writer(self, name, header):
            f = (self.args.output / name).open('w', buffering=1)
            self.files.append(f)
            w = csv.writer(f)
            w.writerow(header)
            return w

        def on_output(self, m):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            twist = m.twist.twist
            values = [p.x, p.y, p.z, q.w, q.x, q.y, q.z,
                      twist.linear.x, twist.linear.y, twist.linear.z,
                      twist.angular.x, twist.angular.y, twist.angular.z,
                      *m.pose.covariance, *m.twist.covariance]
            self.output.writerow([stamp(m), time.monotonic(), p.x, p.y, p.z, q.w, q.x, q.y, q.z,
                                  int(all(math.isfinite(v) for v in values))])

        def on_tf(self, m):
            for tf in m.transforms:
                if tf.header.frame_id == 'map' and tf.child_frame_id == 'odom':
                    p, q = tf.transform.translation, tf.transform.rotation
                    self.tf_output.writerow([stamp(tf), time.monotonic(), p.x, p.y, p.z, q.w, q.x, q.y, q.z])

        def on_diag(self, m):
            self.diag.write(json.dumps({'t': stamp(m), 'arrival': time.monotonic(),
                'status': [{'name': s.name, 'level': int.from_bytes(s.level, 'little') if isinstance(s.level, bytes) else int(s.level), 'message': s.message,
                            'values': {v.key: v.value for v in s.values}} for s in m.status]}) + '\n')

        def fault(self, kind, m, relative):
            s = self.args.scenario
            active = self.args.fault_at <= relative < self.fault_end
            affected = (s == 'all_stale' or s in ('duplicates', 'out_of_order') or
                (s in ('gnss30', 'gnss120') and kind in ('gps_pos', 'gps_vel')) or
                (s == 'gnss_jump' and kind == 'gps_pos') or
                (s in ('ins_restart', 'heading_loss') and kind in ('ekf_nav', 'ekf_quat')) or
                (s in ('lio1', 'lio5', 'lio_restart', 'time_jump') and kind == 'lio'))
            if affected and (active or (s == 'lio_restart' and relative >= self.args.fault_at)):
                self.injected_first.setdefault(kind, stamp(m) + (OFFSET if kind == 'lio' else 0))
            if active and (s == 'all_stale' or
                           (s in ('gnss30', 'gnss120') and kind in ('gps_pos', 'gps_vel')) or
                           (s in ('lio1', 'lio5') and kind == 'lio') or
                           (s == 'ins_restart' and kind in ('ekf_nav', 'ekf_quat') and relative < self.args.fault_at + 2)):
                return []
            if active and s == 'gnss_jump' and kind == 'gps_pos':
                m.latitude += 5 / 111320
            if (s == 'ins_restart' and relative >= self.args.fault_at + 2 and kind == 'ekf_nav' and
                    (self.args.ins_bias_duration_s == 0 or relative < self.fault_end)):
                m.latitude += 20 / 111320
            if active and s == 'heading_loss' and kind in ('ekf_nav', 'ekf_quat'):
                m.status.heading_valid = False
            if s == 'lio_restart' and relative >= self.args.fault_at and kind == 'lio':
                p, q = m.pose.pose.position, m.pose.pose.orientation
                rot = Rotation.from_quat([q.x, q.y, q.z, q.w])
                xyz = np.array([p.x, p.y, p.z])
                if self.origin is None:
                    self.origin = (xyz, rot)
                xyz = self.origin[1].inv().apply(xyz - self.origin[0])
                quat = (self.origin[1].inv() * rot).as_quat()
                p.x, p.y, p.z = map(float, xyz)
                q.x, q.y, q.z, q.w = map(float, quat)
            if active and s == 'time_jump' and kind == 'lio':
                set_stamp(m, stamp(m) + 10)
            result = [m]
            if s == 'gnss120' and kind == 'gps_pos' and self.fault_end <= relative < self.fault_end + 2:
                glitch = self.args.return_glitch
                self.counts['return_glitch_samples'] = self.counts.get('return_glitch_samples', 0) + 1
                if glitch == 'burst' or (glitch == 'spike' and self.counts['return_glitch_samples'] == 1):
                    m.latitude += 100 / 111320
                elif glitch == 'rejected':
                    m.latitude += 10000 / 111320
                elif glitch == 'stale':
                    set_stamp(m, stamp(m) - 1)
                elif glitch == 'bad_covariance':
                    m.position_accuracy.z = float('nan')
                elif glitch == 'duplicates':
                    result.append(copy.deepcopy(m))
            if active and s == 'duplicates':
                result.append(copy.deepcopy(m))
            if active and s == 'out_of_order' and kind in self.previous:
                result.append(self.previous[kind])
            if s == 'out_of_order':
                self.previous[kind] = copy.deepcopy(m)
            return result

        def sensor(self, kind, m):
            t = stamp(m)
            if self.first is None:
                self.first = t
                self.i = int(np.searchsorted(self.due, t))
            self.latest = max(self.latest, t)
            relative = t - self.first
            self.counts[kind] = self.counts.get(kind, 0) + 1
            if kind in ('ekf_nav', 'ekf_quat') and t - self.last_availability.get(kind, 0) >= .1:
                self.availability.writerow([t, kind, int(m.status.heading_valid), int(m.status.position_valid), int(m.status.solution_mode)])
                self.last_availability[kind] = t
            if kind in ('ekf_nav', 'ekf_quat') and m.status.heading_valid:
                self.counts[kind + '_heading_valid'] = self.counts.get(kind + '_heading_valid', 0) + 1
            if kind == 'gps_pos':
                while self.i < len(self.data) and self.due[self.i] <= t:
                    row = self.data[self.i]
                    l = Odometry()
                    set_stamp(l, float(row['timestamp']))
                    l.header.frame_id, l.child_frame_id = 'odom', 'base_link'
                    p, q = l.pose.pose.position, l.pose.pose.orientation
                    p.x, p.y, p.z = float(row['x']), float(row['y']), float(row['z'])
                    q.w, q.x, q.y, q.z = (float(row[k]) for k in ('qw', 'qx', 'qy', 'qz'))
                    for out in self.fault('lio', l, relative):
                        self.lio_pub.publish(out)
                    self.i += 1
            for out in self.fault(kind, m, relative):
                if kind in ('ekf_nav', 'ekf_quat') and self.args.fault_at <= relative < self.fault_end:
                    self.counts[kind + '_injected_delivered'] = self.counts.get(kind + '_injected_delivered', 0) + 1
                    if out.status.position_valid and out.status.heading_valid:
                        self.counts[kind + '_injected_valid'] = self.counts.get(kind + '_injected_valid', 0) + 1
                self.pubs[kind].publish(out)

    return FaultRelay(args)


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    ap.add_argument('scenario', choices=SCENARIOS)
    ap.add_argument('output', type=Path)
    ap.add_argument('--duration', type=float, default=60)
    ap.add_argument('--fault-at', type=float, default=20)
    ap.add_argument('--ins', action=argparse.BooleanOptionalAction, default=True,
                    help='INS on for fault runs; --no-ins reproduces the standard ROS check')
    ap.add_argument('--correction-guard', action='store_true', help='bound large output corrections to 3 m/s and 2 m/s^2')
    ap.add_argument('--robustness', action='store_true', help='enable optional LIO reset/future guards')
    ap.add_argument('--ins-bias-duration-s', type=float, default=0,
                    help='seconds of biased INS after its 2 s restart; 0 retains legacy persistent bias')
    ap.add_argument('--return-glitch', choices=['none', 'spike', 'burst', 'stale', 'duplicates', 'bad_covariance', 'rejected'], default='none')
    ap.add_argument('--output-correction-speed-mps', type=float)
    ap.add_argument('--output-correction-accel-mps2', type=float)
    ap.add_argument('--output-reanchor-offset-m', type=float, default=0)
    ap.add_argument('--output-reanchor-confirm-s', type=float, default=5)
    ap.add_argument('--output-reanchor-max-std-m', type=float, default=1)
    ap.add_argument('--lio-reset-jump-m', type=float)
    ap.add_argument('--lio-future-tolerance-s', type=float)
    ap.add_argument('--node', default=os.environ.get('FUSION_NODE', str(ROOT.parent / 'build_se3/fusion_node')))
    ap.add_argument('--start', type=float, default=2440)
    ap.add_argument('--rate', type=float, default=1)
    ap.add_argument('--timeout-s', type=float, default=0, help='wall watchdog override for long, IO-limited checks')
    return ap


def settings_from(args):
    """Validate harness options and derive the node guard settings."""
    if not math.isfinite(args.ins_bias_duration_s) or args.ins_bias_duration_s < 0:
        raise ValueError('--ins-bias-duration-s must be finite and nonnegative')
    settings = {
        'output_correction_speed_mps': args.output_correction_speed_mps if args.output_correction_speed_mps is not None else (3.0 if args.correction_guard else 0.0),
        'output_correction_accel_mps2': args.output_correction_accel_mps2 if args.output_correction_accel_mps2 is not None else (2.0 if args.correction_guard else 0.0),
        'output_reanchor_offset_m': args.output_reanchor_offset_m,
        'output_reanchor_confirm_s': args.output_reanchor_confirm_s,
        'output_reanchor_max_std_m': args.output_reanchor_max_std_m,
        'lio_reset_jump_m': args.lio_reset_jump_m if args.lio_reset_jump_m is not None else (50.0 if args.robustness else 0.0),
        'lio_future_tolerance_s': args.lio_future_tolerance_s if args.lio_future_tolerance_s is not None else (1.0 if args.robustness else 0.0),
    }
    if any(not math.isfinite(v) or v < 0 for v in settings.values()):
        raise ValueError('guard parameters must be finite and nonnegative')
    if settings['output_reanchor_confirm_s'] <= 0 or settings['output_reanchor_max_std_m'] <= 0:
        raise ValueError('re-anchor dwell and standard deviation must be positive')
    if settings['output_reanchor_offset_m'] > 0 and min(settings['output_correction_speed_mps'], settings['output_correction_accel_mps2']) <= 0:
        raise ValueError('re-anchor requires both correction limits')
    if args.return_glitch != 'none' and args.scenario != 'gnss120':
        raise ValueError('--return-glitch requires gnss120')
    if args.scenario == 'gnss120' and args.duration < args.fault_at + 135:
        raise ValueError('gnss120 needs duration >= fault-at + 135 s')
    # ROS distinguishes integer and double overrides, including parser defaults.
    return {key: float(value) for key, value in settings.items()}


def main():
    ap = build_parser()
    args = ap.parse_args()
    if not BAG or not LIO:
        ap.error('set SE3_FAULT_BAG and SE3_FAULT_LIO_CSV to the recorded inputs')
    try:
        settings = settings_from(args)
    except ValueError as exc:
        ap.error(str(exc))
    import rclpy
    replay_lock = open('/tmp/pass6_ros_replay.lock', 'w')
    fcntl.flock(replay_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    args.output.mkdir(parents=True, exist_ok=False)
    subprocess.run(['free', '-m'], check=True)
    # Reuse the owned-process RSS sampler/cleanup discipline of the A runner.
    jobs, logs = [], []
    peaks = {}
    rclpy.init()
    # Raise through finally so a supervisor TERM also cleans owned groups.
    def terminate(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    n = Relay(args)

    def launch(name, cmd):
        log = (args.output / (name + '.log')).open('w')
        logs.append(log)
        p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        jobs.append(p)
        return p

    mf = (args.output / 'memory.csv').open('w', buffering=1)
    mw = csv.writer(mf)
    mw.writerow(['wall', 'pid', 'rss_kib', 'command', 'available_kib'])
    next_sample = 0

    def spin():
        nonlocal next_sample
        rclpy.spin_once(n, timeout_sec=.05)
        if time.monotonic() < next_sample:
            return
        next_sample = time.monotonic() + .5
        available = int(next(x.split()[1] for x in Path('/proc/meminfo').read_text().splitlines()
                             if x.startswith('MemAvailable:')))
        total = 0
        for row in subprocess.check_output(['ps', '-eo', 'pid=,pgid=,rss=,comm='], text=True).splitlines():
            pid, group, rss, command = row.split(None, 3)
            if int(group) not in {p.pid for p in jobs} and int(pid) != os.getpid():
                continue
            rss = int(rss)
            total += rss
            key = pid + ':' + command
            peaks[key] = max(peaks.get(key, 0), rss)
            mw.writerow([time.monotonic(), pid, rss, command, available])
        peaks['total'] = max(peaks.get('total', 0), total)
        if total > 4800 * 1024 or available < 2300 * 1024:
            raise RuntimeError('Memory limit; FAILED measurement')
        if any(p.poll() is not None for p in jobs):
            raise RuntimeError('Process exited; FAILED measurement')

    completed = False
    binary_hash = hashlib.sha256(Path(args.node).read_bytes()).hexdigest()
    try:
        launch('node', [args.node, '--ros-args', '--params-file',
            str(ROOT / 'config/demo.yaml'), '-p', 'lio_time_offset_s:=' + str(OFFSET),
            '-p', 'use_ins_pose:=' + str(args.ins).lower(), '-p', 'use_ins_heading:=' + str(args.ins).lower(),
            '-p', 'csv_dir:=' + str(args.output.resolve()),
            '-p', 'iekf_iterations:=2', '-p', 'adaptive_r_alpha:=0.2'] +
            [part for key, value in settings.items() for part in ('-p', key + ':=' + str(float(value)))])
        until = time.monotonic() + 3
        while time.monotonic() < until:
            spin()
        topics = ['/sbg/' + k for k in n.pubs]
        player = launch('player', ['ros2', 'bag', 'play', BAG, '--storage', 'mcap',
            '--read-ahead-queue-size', '100', '--clock', '100', '--rate', str(args.rate),
            '--start-offset', str(args.start), '--topics', *topics, '--remap',
            *[t + ':=/pass6/input/' + t.split('/')[-1] for t in topics]])
        until = time.monotonic() + (args.timeout_s or args.duration / args.rate + 90)
        while n.first is None or n.latest - n.first < args.duration:
            spin()
            if time.monotonic() > until:
                raise RuntimeError('Replay timed out; FAILED measurement')
        os.killpg(player.pid, signal.SIGINT)
        until = time.monotonic() + 2
        while time.monotonic() < until:
            rclpy.spin_once(n, timeout_sec=.05)
        completed = True
    finally:
        for p in reversed(jobs):
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        for p in reversed(jobs):
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        mf.close()
        for f in logs + n.files:
            f.close()
        (args.output / 'run.json').write_text(json.dumps({
            'scenario': args.scenario, 'start': args.start, 'rate': args.rate, 'ins': args.ins,
            'complete': completed, 'node_sha256': binary_hash, 'correction_guard': args.correction_guard,
            'parameters': settings, 'return_glitch': args.return_glitch, 'ins_bias_duration_s': args.ins_bias_duration_s, 'duration': args.duration, 'timeout_s': args.timeout_s,
            'rmw': os.environ.get('RMW_IMPLEMENTATION', 'default'),
            'lio_time_offset': OFFSET, 'lio_latency': -.06,
            'first': n.first, 'latest': n.latest, 'fault_start': args.fault_at, 'robustness': args.robustness,
            'fault_end': n.fault_end, 'injected_first': n.injected_first, 'counts': n.counts, 'peak_rss_kib': peaks}, indent=2) + '\n')
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
