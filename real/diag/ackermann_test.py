#!/usr/bin/env python3
import csv
import json
import math
import os
import signal
import statistics
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import diaglib

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)

RATE_HZ = 50.0
LATENCY_GATE_S = 0.15
LATENCY_MOVE_MPS = 0.02


class Abort(Exception):
    pass


class Rig(Node):
    def __init__(self, session):
        super().__init__('limo_ackermann_test')
        self.session = session
        self.stopping = False
        self.odom_t = None
        if session.sim:
            self.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
        t = session.cfg.get('topics', {})
        self.pub = self.create_publisher(Twist, t.get('cmd_vel', '/cmd_vel'), 1)
        self.odom = None
        self.odom_filtered = None
        self.imu = None
        self.status = None
        self.odom_count = 0
        self.filtered_count = 0
        self.imu_count = 0
        self.status_count = 0
        self.create_subscription(Odometry, t.get('odom', '/odom'), self._odom, SENSOR_QOS)
        self.filtered_topics = diaglib.filtered_odom_names(t)
        for name in self.filtered_topics:
            self.create_subscription(Odometry, name, self._filtered, SENSOR_QOS)
        self.imu_topic = t.get('imu', '/imu')
        self.create_subscription(Imu, self.imu_topic, self._imu, SENSOR_QOS)
        self.status_type = None
        self._subscribe_status(t.get('limo_status', '/limo_status'))

    def _subscribe_status(self, topic):
        try:
            from rosidl_runtime_py.utilities import get_message
            names = dict(self.get_topic_names_and_types())
            if topic not in names:
                return
            self.status_type = names[topic][0]
            self.create_subscription(get_message(self.status_type), topic,
                                     self._status, SENSOR_QOS)
        except Exception:
            self.status_type = None

    def _odom(self, m):
        self.odom = m
        self.odom_count += 1
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        age=self.get_clock().now().nanoseconds*1e-9-stamp
        p=m.pose.pose.position;q=m.pose.pose.orientation;t=m.twist.twist
        values=(p.x,p.y,q.x,q.y,q.z,q.w,t.linear.x,t.angular.z)
        valid=(all(math.isfinite(v) for v in values)
               and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)<.1)
        if valid and math.isfinite(age) and -.1<=age<=.5:
            self.odom_t=time.time()-max(age,0.)
        else:
            self.odom_t=None

    def _filtered(self, m):
        self.odom_filtered = m
        self.filtered_count += 1

    def _imu(self, m):
        self.imu = m
        self.imu_count += 1

    def _status(self, m):
        self.status = m
        self.status_count += 1

    def spin(self, seconds):
        t_end = time.time() + seconds
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def resolve_imu(self):
        alt = diaglib.find_topic_of_type(self, 'sensor_msgs/msg/Imu', (self.imu_topic,))
        if not alt or alt == self.imu_topic:
            return None
        print('%s is not published here, subscribing to %s instead'
              % (self.imu_topic, alt))
        self.imu_topic = alt
        self.create_subscription(Imu, alt, self._imu, SENSOR_QOS)
        self.spin(1.0)
        return alt

    def wait_for(self, name, getter, seconds):
        t_end = time.time() + seconds
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if getter() is not None:
                return True
            if self.session.expired():
                break
        self.session.note_missing(name, 'no message within %.0fs' % seconds)
        return False

    def publish(self, v, w):
        reason=None
        if not (math.isfinite(v) and math.isfinite(w)):
            reason='nonfinite diagnostic command'
        elif (abs(v)>1e-8 or abs(w)>1e-8) and (self.odom_t is None or time.time()-self.odom_t>.5):
            reason='odometry missing or stale during diagnostic motion'
        if self.stopping or reason:
            v=w=0.
        wire_v, wire_w = diaglib.stop_safe_cmd(v, w)
        msg = Twist()
        msg.linear.x = wire_v
        msg.angular.z = wire_w
        self.pub.publish(msg)
        if reason:
            raise Abort(reason)

    def halt(self, n=10):
        for _ in range(n):
            self.publish(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.005)
            time.sleep(0.01)

    def pose(self):
        if self.odom is None:
            return None
        p = self.odom.pose.pose.position
        return p.x, p.y, diaglib.yaw_from_quat(self.odom.pose.pose.orientation)

    def filtered_pose(self):
        if self.odom_filtered is None:
            return None
        p = self.odom_filtered.pose.pose.position
        return p.x, p.y, diaglib.yaw_from_quat(self.odom_filtered.pose.pose.orientation)

    def sample(self, t, v_cmd, w_cmd):
        o = self.odom
        f = self.odom_filtered
        i = self.imu
        row = {
            't': round(t, 4), 'v_cmd': v_cmd, 'w_cmd': w_cmd,
            'odom_x': None, 'odom_y': None, 'odom_yaw': None,
            'odom_v': None, 'odom_w': None,
            'imu_gyro_z': None, 'imu_acc_x': None,
            'filt_x': None, 'filt_y': None, 'filt_yaw': None,
        }
        if o is not None:
            p = o.pose.pose.position
            row['odom_x'] = p.x
            row['odom_y'] = p.y
            row['odom_yaw'] = diaglib.yaw_from_quat(o.pose.pose.orientation)
            row['odom_v'] = o.twist.twist.linear.x
            row['odom_w'] = o.twist.twist.angular.z
        if i is not None:
            row['imu_gyro_z'] = i.angular_velocity.z
            row['imu_acc_x'] = i.linear_acceleration.x
        if f is not None:
            p = f.pose.pose.position
            row['filt_x'] = p.x
            row['filt_y'] = p.y
            row['filt_yaw'] = diaglib.yaw_from_quat(f.pose.pose.orientation)
        return row


class Tester:
    def __init__(self, session, rig, args):
        self.s = session
        self.rig = rig
        self.args = args
        d = session.cfg.get('diag', {})
        self.dur_max = float(d.get('test_duration_s', 4.0))
        self.pause = float(d.get('pause_between_s', 2.0))
        self.straight_limit = float(d.get('straight_limit_m', 1.5))
        self.yaw_limit = float(d.get('sweep_yaw_limit_rad', 2 * math.pi))
        self.v_cap = float(args.max_speed)
        self.v_valid_fraction = float(d.get('min_speed_fraction', 0.5))
        self.rows = []
        self.results = {}
        self.aborts = []

    def clamp(self, v):
        return max(-self.v_cap, min(self.v_cap, v))

    def drive(self, label, v, w, duration=None, settle=0.0, limit_distance=True):
        duration = min(self.dur_max, duration if duration else self.dur_max)
        v = self.clamp(v)
        if self.s.expired():
            raise Abort('overall timeout reached before %s' % label)
        print('  run %-28s v=%+.2f w=%+.3f for %.1fs' % (label, v, w, duration))
        start = self.rig.pose()
        yaw0 = start[2] if start else None
        yaw_acc = 0.0
        yaw_prev = yaw0
        rows = []
        t0 = time.time()
        stop_reason = 'duration'
        dt = 1.0 / RATE_HZ
        while True:
            now = time.time()
            t = now - t0
            if t >= duration:
                break
            self.rig.publish(v, w)
            rclpy.spin_once(self.rig, timeout_sec=dt * 0.5)
            row = self.rig.sample(t, v, w)
            row['test'] = label
            row['phase'] = 'drive'
            rows.append(row)
            here = self.rig.pose()
            if here is not None and yaw_prev is not None:
                yaw_acc += abs(diaglib.wrap(here[2] - yaw_prev))
                yaw_prev = here[2]
            if self.args.floor and here is not None and start is not None:
                if limit_distance:
                    d = math.hypot(here[0] - start[0], here[1] - start[1])
                    if d > self.straight_limit:
                        stop_reason = 'distance limit %.2f m' % self.straight_limit
                        break
                if yaw_acc > self.yaw_limit:
                    stop_reason = 'cumulative yaw limit %.2f rad' % self.yaw_limit
                    break
            if self.s.expired():
                stop_reason = 'overall timeout'
                break
            time.sleep(max(0.0, dt - (time.time() - now)))
        self.rig.halt()
        t_stop = time.time()
        if settle > 0:
            while time.time() - t_stop < settle:
                self.rig.publish(0.0, 0.0)
                rclpy.spin_once(self.rig, timeout_sec=0.01)
                row = self.rig.sample(time.time() - t0, 0.0, 0.0)
                row['test'] = label
                row['phase'] = 'coast'
                rows.append(row)
                time.sleep(0.01)
        if stop_reason != 'duration':
            print('    stopped early: %s' % stop_reason)
            self.aborts.append({'test': label, 'reason': stop_reason})
        self.rows.extend(rows)
        return {'rows': rows, 'stop_reason': stop_reason, 'start': start,
                'end': self.rig.pose(), 't_cmd_zero': t_stop - t0,
                'v_cmd': v, 'w_cmd': w, 'duration': duration}

    def rest(self):
        t_end = time.time() + self.pause
        while time.time() < t_end:
            self.rig.publish(0.0, 0.0)
            rclpy.spin_once(self.rig, timeout_sec=0.02)

    def step_gate(self, text):
        self.rest()
        if not self.s.confirm(text):
            raise Abort('operator stopped at: %s' % text)


def speed_is_trustworthy(v_meas, v_cmd, fraction):
    if v_meas is None or v_meas != v_meas or not v_cmd:
        return False
    return abs(v_meas) >= abs(v_cmd) * fraction


def seg(rows, frac_lo, frac_hi, key):
    if not rows:
        return []
    t0, t1 = rows[0]['t'], rows[-1]['t']
    span = t1 - t0
    lo, hi = t0 + span * frac_lo, t0 + span * frac_hi
    return [r[key] for r in rows if lo <= r['t'] <= hi and r.get(key) is not None]


def rise_time(rows, target, key='odom_v'):
    for r in rows:
        v = r.get(key)
        if v is not None and abs(v) >= abs(target) * 0.632:
            return r['t']
    return None


def test_straight(T, speeds):
    out = []
    for v in speeds:
        T.step_gate('straight v=%+.2f m/s - clear %.1f m ahead' % (v, T.straight_limit))
        d = T.drive('straight_v%+.2f' % v, v, 0.0)
        rows = d['rows']
        v_meas = seg(rows, 0.5, 1.0, 'odom_v')
        w_meas = seg(rows, 0.5, 1.0, 'odom_w')
        g_meas = seg(rows, 0.5, 1.0, 'imu_gyro_z')
        v_mean = diaglib.mean(v_meas)
        rec = {
            'v_cmd': v,
            'v_odom_mean': v_mean,
            'v_odom_stdev': statistics.pstdev(v_meas) if len(v_meas) > 1 else None,
            'tracking_ratio': (v_mean / v) if v and v_mean == v_mean else None,
            'rise_time_63_s': rise_time(rows, v),
            'yaw_rate_odom_mean': diaglib.mean(w_meas),
            'gyro_z_mean': diaglib.mean(g_meas),
            'samples': len(v_meas),
            'speed_trustworthy': speed_is_trustworthy(v_mean, v, T.v_valid_fraction),
            'stop_reason': d['stop_reason'],
        }
        if d['start'] and d['end']:
            rec['odom_distance_m'] = math.hypot(d['end'][0] - d['start'][0],
                                                d['end'][1] - d['start'][1])
            rec['odom_yaw_change_rad'] = diaglib.wrap(d['end'][2] - d['start'][2])
            if rec['odom_distance_m'] > 1e-3:
                rec['lateral_drift_per_m'] = rec['odom_yaw_change_rad'] / rec['odom_distance_m']
        print('    v_odom=%s ratio=%s rise63=%s s yaw_rate=%s rad/s'
              % (diaglib.fmt(rec['v_odom_mean']), diaglib.fmt(rec['tracking_ratio']),
                 diaglib.fmt(rec['rise_time_63_s']), diaglib.fmt(rec['yaw_rate_odom_mean'], 4)))
        out.append(rec)
    return out


def test_curvature(T, speeds, kappas):
    out = []
    for v in speeds:
        for sign, side in ((1.0, 'left'), (-1.0, 'right')):
            for k in kappas:
                w = sign * k * v
                T.step_gate('curvature v=%.2f kappa_cmd=%+.2f (%s) - re-centre the robot'
                            % (v, sign * k, side))
                d = T.drive('kappa_v%.2f_%s_k%.2f' % (v, side, k), v, w,
                            limit_distance=False)
                rows = d['rows']
                v_meas = diaglib.mean(seg(rows, 0.5, 1.0, 'odom_v'))
                w_odom = diaglib.mean(seg(rows, 0.5, 1.0, 'odom_w'))
                w_imu = diaglib.mean(seg(rows, 0.5, 1.0, 'imu_gyro_z'))
                ok = speed_is_trustworthy(v_meas, v, T.v_valid_fraction)
                k_odom = (w_odom / v_meas) if ok else None
                k_imu = (w_imu / v_meas) if ok else None
                rec = {
                    'v_cmd': v, 'side': side, 'kappa_cmd': k, 'w_cmd': w,
                    'v_odom_mean': v_meas,
                    'yaw_rate_odom': w_odom, 'yaw_rate_imu': w_imu,
                    'kappa_odom': abs(k_odom) if k_odom is not None else None,
                    'kappa_imu': abs(k_imu) if k_imu is not None else None,
                    'ratio_odom': (abs(k_odom) / k) if k_odom is not None and k else None,
                    'ratio_imu': (abs(k_imu) / k) if k_imu is not None and k else None,
                    'speed_trustworthy': ok,
                    'stop_reason': d['stop_reason'],
                }
                if not ok:
                    rec['invalid_reason'] = (
                        'v_odom %s is under %.0f%% of the commanded %.2f m/s, so '
                        'kappa = yaw_rate / v is meaningless'
                        % (diaglib.fmt(v_meas), 100 * T.v_valid_fraction, v))
                    print('    kappa_cmd=%.2f %-5s DISCARDED: %s'
                          % (k, side, rec['invalid_reason']))
                else:
                    print('    kappa_cmd=%.2f %-5s kappa_odom=%s kappa_imu=%s ratio=%s'
                          % (k, side, diaglib.fmt(rec['kappa_odom']),
                             diaglib.fmt(rec['kappa_imu']), diaglib.fmt(rec['ratio_odom'])))
                out.append(rec)
    return out


def curvature_summary(records):
    out = {}
    for v in sorted({r['v_cmd'] for r in records}):
        per_side = {}
        for side in ('left', 'right'):
            rs = [r for r in records if r['v_cmd'] == v and r['side'] == side
                  and r['kappa_odom'] is not None and r.get('speed_trustworthy')]
            if not rs:
                continue
            k_max = max(r['kappa_odom'] for r in rs)
            sat = None
            for r in sorted(rs, key=lambda r: r['kappa_cmd']):
                if r['ratio_odom'] is not None and r['ratio_odom'] >= 0.85:
                    sat = r['kappa_cmd']
            per_side[side] = {
                'kappa_realized_max': k_max,
                'kappa_cmd_at_max': max(rs, key=lambda r: r['kappa_odom'])['kappa_cmd'],
                'saturation_kappa_cmd': sat,
                'mean_ratio': diaglib.mean([r['ratio_odom'] for r in rs]),
            }
        entry = {'per_side': per_side}
        if 'left' in per_side and 'right' in per_side:
            l = per_side['left']['kappa_realized_max']
            r = per_side['right']['kappa_realized_max']
            m = 0.5 * (l + r)
            entry['lr_diff_ratio'] = abs(l - r) / m if m > 1e-9 else None
            entry['lr_note'] = 'left %.3f vs right %.3f 1/m' % (l, r)
        out['v=%.2f' % v] = entry
    return out


def test_stop_distance(T, speeds):
    out = []
    for v in speeds:
        T.step_gate('stopping distance at v=%.2f - clear %.1f m ahead'
                    % (v, T.straight_limit))
        d = T.drive('stop_v%.2f' % v, v, 0.0, duration=min(T.dur_max, 2.5), settle=2.0)
        rows = d['rows']
        coast = [r for r in rows if r['phase'] == 'coast' and r['odom_x'] is not None]
        drive_rows = [r for r in rows if r['phase'] == 'drive' and r['odom_x'] is not None]
        v_before = diaglib.mean(seg(drive_rows, 0.6, 1.0, 'odom_v'))
        rec = {'v_cmd': v, 'v_before_stop': v_before, 'stop_reason': d['stop_reason'],
               'speed_trustworthy': speed_is_trustworthy(v_before, v, T.v_valid_fraction)}
        if not rec['speed_trustworthy']:
            rec['invalid_reason'] = (
                'the robot only reached %s m/s of the commanded %.2f, so the stopping '
                'distance says nothing' % (diaglib.fmt(v_before), v))
            print('    DISCARDED: %s' % rec['invalid_reason'])
        if coast and drive_rows:
            x0, y0 = drive_rows[-1]['odom_x'], drive_rows[-1]['odom_y']
            dist = 0.0
            px, py = x0, y0
            t_still = None
            for r in coast:
                dist += math.hypot(r['odom_x'] - px, r['odom_y'] - py)
                px, py = r['odom_x'], r['odom_y']
                if t_still is None and r.get('odom_v') is not None and abs(r['odom_v']) < 0.02:
                    t_still = r['t'] - d['t_cmd_zero']
            rec['stop_distance_m'] = dist
            rec['stop_distance_straight_m'] = math.hypot(coast[-1]['odom_x'] - x0,
                                                         coast[-1]['odom_y'] - y0)
            rec['time_to_still_s'] = t_still
        print('    stop distance=%s m, time to still=%s s'
              % (diaglib.fmt(rec.get('stop_distance_m')), diaglib.fmt(rec.get('time_to_still_s'))))
        out.append(rec)
    return out


def test_reverse(T):
    out = []
    for v in (-0.1, -0.2):
        T.step_gate('reverse v=%+.2f - clear %.1f m behind' % (v, T.straight_limit))
        d = T.drive('reverse_v%+.2f' % v, v, 0.0)
        rows = d['rows']
        v_meas = diaglib.mean(seg(rows, 0.5, 1.0, 'odom_v'))
        out.append({
            'kind': 'straight', 'v_cmd': v, 'v_odom_mean': v_meas,
            'tracking_ratio': (v_meas / v) if v and v_meas == v_meas else None,
            'yaw_rate_odom': diaglib.mean(seg(rows, 0.5, 1.0, 'odom_w')),
            'gyro_z': diaglib.mean(seg(rows, 0.5, 1.0, 'imu_gyro_z')),
            'stop_reason': d['stop_reason'],
        })
        T.step_gate('reverse v=%+.2f with kappa_cmd=1.0 left' % v)
        d = T.drive('reverse_v%+.2f_k1.0' % v, v, 1.0 * abs(v), limit_distance=False)
        rows = d['rows']
        v_meas = diaglib.mean(seg(rows, 0.5, 1.0, 'odom_v'))
        w_meas = diaglib.mean(seg(rows, 0.5, 1.0, 'odom_w'))
        out.append({
            'kind': 'steered', 'v_cmd': v, 'kappa_cmd': 1.0,
            'v_odom_mean': v_meas, 'yaw_rate_odom': w_meas,
            'kappa_odom': abs(w_meas / v_meas) if v_meas and abs(v_meas) > 1e-3 else None,
            'stop_reason': d['stop_reason'],
        })
    return out


def test_deadtime(T):
    T.step_gate('forward/reverse reversal - clear %.1f m both ways' % T.straight_limit)
    half = min(1.5, T.dur_max / 2.0)
    first = T.drive('deadtime_fwd', 0.2, 0.0, duration=half)
    rows = []
    t0 = time.time()
    dt = 1.0 / RATE_HZ
    while time.time() - t0 < half:
        T.rig.publish(-0.2, 0.0)
        rclpy.spin_once(T.rig, timeout_sec=dt * 0.5)
        row = T.rig.sample(time.time() - t0, -0.2, 0.0)
        row['test'] = 'deadtime_rev'
        row['phase'] = 'drive'
        rows.append(row)
        time.sleep(max(0.0, dt - (time.time() - t0) % dt))
    T.rig.halt()
    T.rows.extend(rows)
    t_sign = None
    t_full = None
    for r in rows:
        v = r.get('odom_v')
        if v is None:
            continue
        if t_sign is None and v < -0.01:
            t_sign = r['t']
        if t_full is None and v < -0.2 * 0.632:
            t_full = r['t']
    return {
        'v_before': diaglib.mean(seg(first['rows'], 0.6, 1.0, 'odom_v')),
        'time_to_sign_flip_s': t_sign,
        'time_to_63pct_reverse_s': t_full,
        'samples': len(rows),
    }


def spawn_load(n):
    procs = []
    for _ in range(max(0, n)):
        procs.append(subprocess.Popen(
            [sys.executable, '-c', 'while True: pass'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
    return procs


def stop_load(procs):
    for p in procs:
        try:
            p.terminate()
        except OSError:
            pass
    for p in procs:
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()


def test_latency(T, reps, speed, load):
    T.step_gate('command latency - %d steps at v=%+.2f m/s, wheels off the ground'
                % (reps, speed))
    speed = T.clamp(speed)
    procs = spawn_load(load)
    recs = []
    dt = 1.0 / RATE_HZ
    try:
        for i in range(reps):
            T.rig.halt()
            t_idle = time.time()
            while time.time() - t_idle < 1.0:
                T.rig.publish(0.0, 0.0)
                rclpy.spin_once(T.rig, timeout_sec=0.01)
            rows = []
            t0 = time.time()
            while time.time() - t0 < 1.5:
                now = time.time()
                T.rig.publish(speed, 0.0)
                rclpy.spin_once(T.rig, timeout_sec=dt * 0.5)
                row = T.rig.sample(now - t0, speed, 0.0)
                row['test'] = 'latency_%02d' % i
                row['phase'] = 'drive'
                rows.append(row)
                time.sleep(max(0.0, dt - (time.time() - now)))
            T.rig.halt()
            T.rows.extend(rows)
            move = next((r['t'] for r in rows if r.get('odom_v') is not None
                         and abs(r['odom_v']) >= LATENCY_MOVE_MPS), None)
            recs.append({'step': i, 'dead_time_s': move,
                         'rise_time_63_s': rise_time(rows, speed),
                         'samples': len(rows)})
            print('    step %d: dead time %s s, rise %s s'
                  % (i, diaglib.fmt(move, 3), diaglib.fmt(recs[-1]['rise_time_63_s'], 3)))
            if T.s.expired():
                break
    finally:
        stop_load(procs)
    dead = [r['dead_time_s'] for r in recs if r['dead_time_s'] is not None]
    rise = [r['rise_time_63_s'] for r in recs if r['rise_time_63_s'] is not None]
    med = statistics.median(dead) if dead else None
    out = {'v_cmd': speed, 'steps': recs, 'load_processes': load,
           'sample_period_s': dt, 'move_threshold_mps': LATENCY_MOVE_MPS,
           'gate_s': LATENCY_GATE_S,
           'loadavg_1min': os.getloadavg()[0], 'cores': os.cpu_count(),
           'dead_time_median_s': med,
           'dead_time_max_s': max(dead) if dead else None,
           'rise_time_median_s': statistics.median(rise) if rise else None,
           'steps_without_motion': len(recs) - len(dead)}
    if med is None:
        out['verdict'] = 'no motion measured - check the wheels and /odom'
    elif med <= LATENCY_GATE_S:
        out['verdict'] = 'under the %.2f s gate: leave race.control.cmd_latency_s at 0.0' \
                         % LATENCY_GATE_S
    else:
        out['verdict'] = 'over the %.2f s gate: set race.control.cmd_latency_s to %.3f' \
                         % (LATENCY_GATE_S, med)
    print('  median dead time %s s, max %s s -> %s'
          % (diaglib.fmt(med, 3), diaglib.fmt(out['dead_time_max_s'], 3), out['verdict']))
    return out

def test_drift(T):
    if not T.s.confirm('--drift: mark the start pose on the floor, then'):
        raise Abort('operator stopped before the drift test')
    start = T.rig.pose()
    start_f = T.rig.filtered_pose()
    if start is None:
        T.s.note_missing('odom', 'drift test needs /odom')
        return {'status': 'missing /odom'}
    print('  drive one lap by hand or by joystick, put the robot back on the mark, then')
    if not T.s.confirm('  the robot is back on the mark'):
        raise Abort('operator stopped during the drift test')
    T.rig.spin(0.5)
    end = T.rig.pose()
    end_f = T.rig.filtered_pose()
    out = {'odom': None, 'odom_filtered': None}
    if end:
        dx, dy = end[0] - start[0], end[1] - start[1]
        travel = math.hypot(dx, dy)
        out['odom'] = {
            'position_error_m': travel,
            'yaw_error_rad': diaglib.wrap(end[2] - start[2]),
            'start': list(start), 'end': list(end),
        }
    if start_f and end_f:
        out['odom_filtered'] = {
            'position_error_m': math.hypot(end_f[0] - start_f[0], end_f[1] - start_f[1]),
            'yaw_error_rad': diaglib.wrap(end_f[2] - start_f[2]),
            'start': list(start_f), 'end': list(end_f),
        }
    else:
        out['odom_filtered'] = {'status': 'missing'}
    try:
        lap = float(input('  lap length driven in metres (Enter to skip): ') or 'nan')
    except (ValueError, EOFError, KeyboardInterrupt):
        lap = float('nan')
    out['lap_length_m'] = lap
    if lap == lap and lap > 0:
        for key in ('odom', 'odom_filtered'):
            v = out.get(key)
            if isinstance(v, dict) and v.get('position_error_m') is not None:
                v['error_per_metre'] = v['position_error_m'] / lap
    return out


def test_measure(T):
    v = min(0.2, T.v_cap)
    k = 1.0
    T.step_gate('--measure: driving a circle at v=%.2f kappa_cmd=%.2f, leave 2 m clear'
                % (v, k))
    d = T.drive('measure_circle', v, k * v, limit_distance=False)
    rows = d['rows']
    v_meas = diaglib.mean(seg(rows, 0.5, 1.0, 'odom_v'))
    w_meas = diaglib.mean(seg(rows, 0.5, 1.0, 'odom_w'))
    k_odom = abs(w_meas / v_meas) if v_meas and abs(v_meas) > 1e-3 else None
    try:
        dia = float(input('  measured circle diameter in metres: ') or 'nan')
    except (ValueError, EOFError, KeyboardInterrupt):
        dia = float('nan')
    out = {'v_cmd': v, 'kappa_cmd': k, 'kappa_odom': k_odom,
           'measured_diameter_m': dia}
    if dia == dia and dia > 0:
        out['kappa_tape'] = 2.0 / dia
        if k_odom:
            out['odom_over_tape'] = k_odom / out['kappa_tape']
    return out


def main():
    ap = diaglib.base_parser('measure how the LIMO follows Ackermann twist commands')
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument('--stand', action='store_true',
                      help='wheels off the ground on a stand: no space limits, no stopping test')
    mode.add_argument('--floor', action='store_true',
                      help='on the floor inside a 2 m x 2 m box: every space limit applies')
    ap.add_argument('--max-speed', type=float, default=None,
                    help='raise the diagnostic speed cap (default from config, 0.3 m/s)')
    ap.add_argument('--fast', action='store_true', help='also run the v=0.5 straight test')
    ap.add_argument('--drift', action='store_true', help='run the lap-closure drift test')
    ap.add_argument('--measure', action='store_true',
                    help='drive a circle and enter the tape-measured diameter')
    ap.add_argument('--reverse', action='store_true', help='run the reverse and reversal tests')
    ap.add_argument('--latency', action='store_true',
                    help='measure the command-to-odometry dead time (needs --stand)')
    ap.add_argument('--latency-only', action='store_true',
                    help='run the latency test alone, nothing else')
    ap.add_argument('--latency-reps', type=int, default=5,
                    help='how many command steps to average (default 5)')
    ap.add_argument('--latency-speed', type=float, default=0.2,
                    help='step command speed in m/s (default 0.2)')
    ap.add_argument('--latency-load', type=int, default=0,
                    help='busy processes to run during the measurement, for the loaded re-check')
    ap.add_argument('--skip-sweep', action='store_true', help='skip the curvature sweep')
    ap.add_argument('--force-mode', action='store_true',
                    help='start even when /limo_status does not report Ackermann')
    args = ap.parse_args()

    if args.latency_only:
        args.latency = True
        args.skip_sweep = True
    if not args.stand and not args.floor:
        print('pass --stand (wheels off the ground) or --floor (on the floor)')
        return 2
    if args.latency and not args.stand:
        print('--latency needs --stand: the step test drives the wheels with no space limit')
        return 2

    session = diaglib.Session(args, 'ackermann_test (%s)' % ('stand' if args.stand else 'floor'),
                               drives=True)
    d = session.cfg.get('diag', {})
    if args.max_speed is None:
        args.max_speed = float(d.get('speed_max_fast_mps', 0.5) if args.fast
                               else d.get('speed_max_mps', 0.3))
    print('speed cap %.2f m/s, %.1fs per test, %.1fs between tests'
          % (args.max_speed, d.get('test_duration_s', 4.0), d.get('pause_between_s', 2.0)))

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    rig = Rig(session)
    T = Tester(session, rig, args)
    report = {
        'model': session.model, 'hostname': session.host, 'config': session.cfg_path,
        'date': time.strftime('%Y-%m-%dT%H:%M:%S'),
        'mode': 'stand' if args.stand else 'floor', 'sim': session.sim,
        'speed_cap': args.max_speed, 'args': vars(args),
    }

    received_signal=[None]
    def panic(signum, frame):
        rig.stopping=True
        if received_signal[0] is None:
            received_signal[0]=signum
            raise Abort('signal %d' % signum)
    signal.signal(signal.SIGINT, panic)
    signal.signal(signal.SIGTERM, panic)

    try:
        rig.spin(1.0)
        if not rig.wait_for('/odom', lambda: rig.odom, 10.0):
            raise Abort('no odometry; refusing diagnostic motion')
        if not rig.wait_for(rig.imu_topic, lambda: rig.imu, 5.0):
            alt = rig.resolve_imu()
            if alt:
                report['imu_topic_substituted'] = alt
        report['imu_topic'] = rig.imu_topic
        if rig.odom_filtered is None:
            session.note_missing('filtered odometry (%s)'
                                 % ', '.join(rig.filtered_topics),
                                 'no message in the startup window')

        want_mode = session.cfg.get('limo_status', {}).get('ackermann_motion_mode', 1)
        mode_val = None
        if rig.status is not None:
            mode_val = getattr(rig.status, 'motion_mode', None)
        report['motion_mode'] = mode_val
        report['motion_mode_expected'] = want_mode
        if session.sim:
            print('sim mode: skipping the motion_mode check, commands go through '
                  'ackermann_twist_adapter')
        elif rig.status is None:
            session.note_missing('/limo_status', 'cannot confirm Ackermann mode')
            if not args.force_mode:
                print('REFUSING to drive: /limo_status never arrived, so the drive mode is '
                      'unknown. Re-run with --force-mode only if you have checked it by hand.')
                report['refused'] = 'no /limo_status'
                raise Abort('no /limo_status')
        elif mode_val != want_mode:
            print('REFUSING to drive: motion_mode=%s, Ackermann is %s' % (mode_val, want_mode))
            if not args.force_mode:
                report['refused'] = 'motion_mode=%s' % mode_val
                raise Abort('motion_mode is not Ackermann')
        else:
            print('motion_mode=%s (Ackermann) confirmed' % mode_val)

        if not session.confirm('ready to drive - keep a hand on the kill switch'):
            raise Abort('operator stopped before the first test')

        if args.latency:
            report['latency'] = test_latency(T, args.latency_reps, args.latency_speed,
                                             args.latency_load)
        else:
            report['latency'] = {}
        speeds = [] if args.latency_only else [0.1, 0.2, 0.3]
        if args.fast and not args.latency_only:
            speeds.append(0.5)
        speeds = [s for s in speeds if s <= args.max_speed + 1e-9]
        report['straight'] = test_straight(T, speeds)
        report['straight_drift'] = [
            {'v_cmd': r['v_cmd'], 'yaw_rate_odom_mean': r.get('yaw_rate_odom_mean'),
             'gyro_z_mean': r.get('gyro_z_mean'),
             'yaw_change_rad': r.get('odom_yaw_change_rad'),
             'yaw_per_metre': r.get('lateral_drift_per_m')}
            for r in report['straight']]

        if not args.skip_sweep:
            kappa_cap = float((session.cfg.get('vehicle') or {})
                              .get('kappa_max_theoretical', 2.2329))
            kappas = [k for k in (0.2, 0.6, 1.0, 1.4, 1.8) if k < kappa_cap - 0.05]
            kappas.append(round(kappa_cap, 2))
            sweep_speeds = [v for v in (0.2, 0.3) if v <= args.max_speed + 1e-9]
            recs = test_curvature(T, sweep_speeds, kappas)
            report['curvature'] = recs
            report['curvature_summary'] = curvature_summary(recs)
        else:
            report['curvature'] = []
            report['curvature_summary'] = {}

        if args.floor and not args.latency_only:
            report['stop_distance'] = test_stop_distance(
                T, [v for v in (0.2, 0.3) if v <= args.max_speed + 1e-9])
        else:
            report['stop_distance'] = []
            print('  skipped the stopping-distance test (needs --floor)')

        if args.reverse:
            report['reverse'] = test_reverse(T)
            report['deadtime'] = test_deadtime(T)
        else:
            report['reverse'] = []
            report['deadtime'] = {}

        if args.drift:
            if args.floor:
                report['drift'] = test_drift(T)
            else:
                report['drift'] = {'status': 'skipped, needs --floor'}
        if args.measure:
            if args.floor:
                report['measure'] = test_measure(T)
            else:
                report['measure'] = {'status': 'skipped, needs --floor'}
    except Abort as exc:
        print('ABORTED: %s' % exc)
        report['aborted'] = str(exc)
    except Exception as exc:
        print('ERROR: %s: %s' % (type(exc).__name__, exc))
        report['error'] = '%s: %s' % (type(exc).__name__, exc)
    finally:
        try:
            rig.halt(10)
        except Exception:
            pass
        report['early_stops'] = T.aborts
        report['missing'] = session.missing
        report['elapsed_s'] = session.elapsed()
        report['message_counts'] = {
            '/odom': rig.odom_count, 'filtered odometry': rig.filtered_count,
            rig.imu_topic: rig.imu_count, '/limo_status': rig.status_count,
        }
        try:
            rig.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()

    write_csv(session, T.rows)
    with open(session.path('ackermann_test.json'), 'w') as fh:
        json.dump(report, fh, indent=2, default=str)
    write_summary(session, report)
    print('wrote %s' % session.logdir)
    return 2 if any(report.get(k) for k in ('error', 'aborted', 'refused')) else 0


def write_csv(session, rows):
    cols = ['test', 'phase', 't', 'v_cmd', 'w_cmd', 'odom_x', 'odom_y', 'odom_yaw',
            'odom_v', 'odom_w', 'imu_gyro_z', 'imu_acc_x', 'filt_x', 'filt_y', 'filt_yaw']
    with open(session.path('ackermann_raw.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow(r)


def write_summary(session, r):
    f = diaglib.fmt
    L = []
    L.append('# ackermann_test - %s @ %s (%s)' % (r['model'], r['hostname'], r['mode']))
    L.append('')
    L.append('- date: %s' % r['date'])
    L.append('- config: `%s`' % r['config'])
    L.append('- sim mode: %s, speed cap: %.2f m/s, elapsed: %s s'
             % (r['sim'], r['speed_cap'], f(r.get('elapsed_s'), 1)))
    L.append('- motion_mode: %s (Ackermann expected %s)'
             % (r.get('motion_mode'), r.get('motion_mode_expected')))
    if r.get('refused'):
        L.append('- **refused to drive**: %s' % r['refused'])
    if r.get('aborted'):
        L.append('- **aborted**: %s' % r['aborted'])
    if r.get('error'):
        L.append('- **error**: %s' % r['error'])
    if r.get('imu_topic_substituted'):
        L.append('- IMU: the configured topic was not published, measured `%s` instead'
                 % r['imu_topic_substituted'])
    L.append('- message counts: %s' % json.dumps(r.get('message_counts', {})))
    L.append('')
    if r.get('missing'):
        L.append('## missing')
        L.append('')
        for m in r['missing']:
            L.append('- **missing** `%s` - %s' % (m['name'], m['why']))
        L.append('')
    if r.get('early_stops'):
        L.append('## tests stopped early by a space limit')
        L.append('')
        for a in r['early_stops']:
            L.append('- `%s`: %s' % (a['test'], a['reason']))
        L.append('')

    lat = r.get('latency') or {}
    if lat:
        L.append('## 0) command latency (step from standstill, wheels up)')
        L.append('')
        L.append('- step v=%s m/s, %d steps, %d busy processes, %s cores, loadavg %s'
                 % (f(lat.get('v_cmd'), 2), len(lat.get('steps') or []),
                    lat.get('load_processes', 0), lat.get('cores'),
                    f(lat.get('loadavg_1min'), 2)))
        L.append('- sample period %s s, motion threshold %s m/s'
                 % (f(lat.get('sample_period_s'), 3), f(lat.get('move_threshold_mps'), 3)))
        L.append('- **dead time median %s s**, max %s s, rise to 63%% median %s s'
                 % (f(lat.get('dead_time_median_s'), 3), f(lat.get('dead_time_max_s'), 3),
                    f(lat.get('rise_time_median_s'), 3)))
        L.append('- gate %s s -> %s' % (f(lat.get('gate_s'), 2), lat.get('verdict')))
        if lat.get('steps_without_motion'):
            L.append('- **%d steps produced no motion**' % lat['steps_without_motion'])
        L.append('')
        L.append('| step | dead time s | rise to 63% s | samples |')
        L.append('|---|---|---|---|')
        for x in lat.get('steps') or []:
            L.append('| %d | %s | %s | %d |'
                     % (x['step'], f(x.get('dead_time_s'), 3), f(x.get('rise_time_63_s'), 3),
                        x.get('samples', 0)))
        L.append('')
    L.append('## a) straight-line speed tracking')
    L.append('')
    L.append('| v_cmd | v_odom | ratio | rise to 63% | odom distance | samples |')
    L.append('|---|---|---|---|---|---|')
    for x in r.get('straight', []):
        L.append('| %+.2f | %s | %s | %s s | %s m | %d |'
                 % (x['v_cmd'], f(x.get('v_odom_mean')), f(x.get('tracking_ratio')),
                    f(x.get('rise_time_63_s')), f(x.get('odom_distance_m')), x.get('samples', 0)))
    L.append('')

    L.append('## b) commanded vs realized curvature')
    L.append('')
    L.append('| v_cmd | side | kappa_cmd | kappa_odom | kappa_imu | ratio (odom) |')
    L.append('|---|---|---|---|---|---|')
    for x in r.get('curvature', []):
        note = '' if x.get('speed_trustworthy') else ' (discarded, v_odom %s)' % f(x.get('v_odom_mean'))
        L.append('| %.2f | %s | %.2f | %s | %s | %s%s |'
                 % (x['v_cmd'], x['side'], x['kappa_cmd'], f(x.get('kappa_odom')),
                    f(x.get('kappa_imu')), f(x.get('ratio_odom')), note))
    L.append('')
    for key, entry in (r.get('curvature_summary') or {}).items():
        L.append('- **%s**' % key)
        for side, s in entry.get('per_side', {}).items():
            L.append('  - %s: max realized kappa %s 1/m at kappa_cmd %s, saturates past '
                     'kappa_cmd %s, mean ratio %s'
                     % (side, f(s['kappa_realized_max']), f(s['kappa_cmd_at_max'], 2),
                        f(s['saturation_kappa_cmd'], 2), f(s['mean_ratio'])))
        if entry.get('lr_diff_ratio') is not None:
            L.append('  - left/right asymmetry %s (%s)'
                     % (f(entry['lr_diff_ratio']), entry.get('lr_note')))
    L.append('')

    L.append('## c) steering pull on a straight command')
    L.append('')
    L.append('| v_cmd | yaw rate (odom) | gyro z | yaw change | yaw per metre |')
    L.append('|---|---|---|---|---|')
    for x in r.get('straight_drift', []):
        L.append('| %+.2f | %s rad/s | %s rad/s | %s rad | %s rad/m |'
                 % (x['v_cmd'], f(x.get('yaw_rate_odom_mean'), 4), f(x.get('gyro_z_mean'), 4),
                    f(x.get('yaw_change_rad'), 4), f(x.get('yaw_per_metre'), 4)))
    L.append('')

    L.append('## d) stopping distance')
    L.append('')
    if r.get('stop_distance'):
        L.append('| v_cmd | v before stop | path length after zero | straight-line | time to still |')
        L.append('|---|---|---|---|---|')
        for x in r['stop_distance']:
            L.append('| %.2f | %s | %s m | %s m | %s s |%s'
                     % (x['v_cmd'], f(x.get('v_before_stop')), f(x.get('stop_distance_m')),
                        f(x.get('stop_distance_straight_m')), f(x.get('time_to_still_s')),
                        '' if x.get('speed_trustworthy') else ' <- discarded'))
    else:
        L.append('- not run')
    L.append('')

    L.append('## e) odometry drift over one lap')
    L.append('')
    dr = r.get('drift')
    if not dr:
        L.append('- not run (pass --drift)')
    elif dr.get('status'):
        L.append('- %s' % dr['status'])
    else:
        L.append('- lap length entered: %s m' % f(dr.get('lap_length_m'), 2))
        for key in ('odom', 'odom_filtered'):
            v = dr.get(key)
            if not isinstance(v, dict) or v.get('status'):
                L.append('- `%s`: **missing**' % key)
                continue
            L.append('- `%s`: position error %s m, yaw error %s rad, %s of the lap length'
                     % (key, f(v.get('position_error_m')), f(v.get('yaw_error_rad'), 4),
                        f(v.get('error_per_metre'))))
    L.append('')

    L.append('## f) reverse and reversal')
    L.append('')
    if r.get('reverse'):
        for x in r['reverse']:
            if x['kind'] == 'straight':
                L.append('- straight v=%+.2f: v_odom %s, ratio %s, yaw rate %s rad/s'
                         % (x['v_cmd'], f(x.get('v_odom_mean')), f(x.get('tracking_ratio')),
                            f(x.get('yaw_rate_odom'), 4)))
            else:
                L.append('- steered v=%+.2f kappa_cmd %s: kappa_odom %s 1/m'
                         % (x['v_cmd'], f(x.get('kappa_cmd'), 2), f(x.get('kappa_odom'))))
    else:
        L.append('- not run (pass --reverse)')
    dt = r.get('deadtime') or {}
    if dt:
        L.append('- forward to reverse: sign flip after %s s, 63%% of reverse speed after %s s'
                 % (f(dt.get('time_to_sign_flip_s')), f(dt.get('time_to_63pct_reverse_s'))))
    L.append('')

    me = r.get('measure')
    L.append('## --measure: circle diameter by tape')
    L.append('')
    if not me:
        L.append('- not run (pass --measure)')
    elif me.get('status'):
        L.append('- %s' % me['status'])
    else:
        L.append('- kappa_cmd %s, kappa from odom %s 1/m, tape diameter %s m -> kappa %s 1/m, '
                 'odom/tape %s'
                 % (f(me.get('kappa_cmd'), 2), f(me.get('kappa_odom')),
                    f(me.get('measured_diameter_m'), 2), f(me.get('kappa_tape')),
                    f(me.get('odom_over_tape'))))
    L.append('')
    L.append('Raw samples: `ackermann_raw.csv`. Full numbers: `ackermann_test.json`.')
    L.append('')
    with open(session.path('summary.md'), 'w') as fh:
        fh.write('\n'.join(L))


if __name__ == '__main__':
    sys.exit(main())
