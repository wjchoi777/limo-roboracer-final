#!/usr/bin/env python3
import csv
import json
import math
import os
import sys
import threading
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'diag'))
import diaglib
import racelib as rl

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from geometry_msgs.msg import Twist, PoseStamped, Point
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException

MAPS_DIR = os.path.join(HERE, 'maps')
SENSOR = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                    durability=QoSDurabilityPolicy.VOLATILE,
                    history=QoSHistoryPolicy.KEEP_LAST, depth=10)
LATCHED = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     history=QoSHistoryPolicy.KEEP_LAST, depth=1)

CSV_COLS = ['t', 'lap', 'mode', 'state', 'map_x', 'map_y', 'map_yaw', 'tf_age',
            'idx', 'lat_err', 'head_err', 'kappa_cmd', 'kappa_pp', 'lat_i',
            'v_cmd', 'v_meas', 'avoiding', 'obs_cells', 'obs_offset', 'speed_cap',
            'gt_x', 'gt_y', 'gt_yaw', 'loc_err_m', 'loc_err_yaw']


class Keyboard(threading.Thread):
    def __init__(self, auto):
        super().__init__(daemon=True)
        self.lines = []
        self.lock = threading.Lock()
        self.auto = auto

    def run(self):
        if self.auto:
            return
        while True:
            try:
                line = input()
            except (EOFError, KeyboardInterrupt):
                return
            with self.lock:
                self.lines.append(line.strip().lower())

    def take(self):
        with self.lock:
            out = self.lines
            self.lines = []
        return out


class RaceNodeReal(Node):
    def __init__(self, session, args, bundle):
        super().__init__('race_node_real')
        if session.sim:
            self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.session = session
        self.args = args
        cfg = session.cfg
        self.cfg = cfg
        topics = cfg.get('topics', {})
        rc = cfg.get('race', {})
        ctl = rc.get('control', {})
        tfc = rc.get('tf', {})
        self.ocfg = rc.get('obstacles', {})
        self.sck = rc.get('selfcheck', {})
        mode = rc.get('modes', {}).get(args.mode, {})

        self.body_half = float(cfg.get('body', {}).get('half_width_plan_m', 0.155))
        self.speed_max = float(mode.get('speed_max', cfg.get('limits', {}).get('speed_max_mps', 1.0)))
        self.a_lat_mode = float(mode.get('a_lat_max', cfg.get('limits', {}).get('a_lat_max', 1.4)))
        self.rate_hz = float(ctl.get('rate_hz', 30.0))
        self.ld_base = float(ctl.get('lookahead_base', 0.20))
        self.ld_gain = float(ctl.get('lookahead_gain', 0.30))
        self.kappa_max = float(ctl.get('kappa_max', 2.0))
        self.kappa_rate = float(ctl.get('kappa_rate_limit', 5.0))
        self.lat_i_gain = float(ctl.get('lat_i_gain', 0.08))
        self.lat_i_clamp = float(ctl.get('lat_i_clamp', 0.15))
        self.lat_i_leak = float(ctl.get('lat_i_leak_s', 2.0))
        self.v_gain = float(ctl.get('speed_cmd_gain', 1.0))
        self.v_min = float(ctl.get('v_min', 0.10))
        self.tf_slow = float(tfc.get('slow_after_s', 0.2))
        self.tf_stop = float(tfc.get('stop_after_s', 0.5))
        self.tf_slow_factor = float(tfc.get('slow_factor', 0.4))

        self.path_xy = bundle['path_xy']
        self.path_heading = bundle['path_heading']
        self.path_normals = bundle['path_normals']
        self.left_b = bundle['left_b']
        self.right_b = bundle['right_b']
        self.n_path = len(self.path_xy)
        ds = bundle['path_ds']
        self.path_s = np.concatenate([[0.0], np.cumsum(ds)])[:-1]
        self.path_len = float(ds.sum())
        base_speed = np.asarray(bundle['path_speed'], dtype=np.float64)
        a_lat_path = float(bundle['meta'].get('a_lat_max', self.a_lat_mode) or self.a_lat_mode)
        scale = math.sqrt(max(self.a_lat_mode, 1e-6) / max(a_lat_path, 1e-6))
        self.path_speed = np.minimum(base_speed * scale, self.speed_max)
        self.field = bundle['field']
        self.meta = bundle['meta']

        mean_ds = self.path_len / self.n_path
        o = self.ocfg
        self.avoid_enable = bool(o.get('enable', True)) and not args.no_avoid
        self.obs_range = float(o.get('range_m', 4.0))
        self.wall_ignore = float(o.get('wall_ignore_m', 0.15))
        self.obs_need = self.body_half + float(o.get('margin_m', 0.20))
        self.obs_need_max = self.body_half + float(o.get('margin_max_m', 0.28))
        self.obs_need_reserve = float(o.get('margin_reserve_m', 0.05))
        self.wall_margin = float(o.get('wall_margin_m', 0.05))
        self.obs_detect_pad = float(o.get('detect_pad_m', 0.25))
        self.obs_memory = float(o.get('memory_s', 3.0))
        self.obs_min_hits = int(o.get('min_hits', 2))
        self.obs_cell = float(o.get('cell_m', 0.05))
        self.obs_shortfall = float(o.get('shortfall_m', 0.25))
        self.obs_ray_step = float(o.get('ray_step_m', 0.025))
        self.use_ray_shortfall = bool(o.get('use_ray_shortfall', False))
        self.obs_max_cells = int(o.get('max_cells', 120))
        self.obs_untrusted_speed = min(float(o.get('untrusted_speed', 0.35)), self.speed_max)
        self.obs_untrusted = False
        self.ramp_in_pts = max(2, int(round(float(o.get('ramp_in_m', 2.5)) / mean_ds)))
        self.ramp_out_pts = max(2, int(round(float(o.get('ramp_out_m', 1.5)) / mean_ds)))
        self.n_ahead = int(round(self.obs_range / mean_ds)) + self.ramp_in_pts
        self.gap_pts = max(2, int(round(0.5 / mean_ds)))
        self.lat_pts = max(1, int(round(float(o.get('lat_window_m', 0.35)) / mean_ds)))
        self.avoid_speed = min(float(o.get('speed_max', 1.0)), self.speed_max)
        self.avoid_speed_min = min(float(o.get('speed_min', 1.0)), self.speed_max)
        self.avoid_slack = float(o.get('slack', 0.0))
        self.avoid_slack_ref = float(o.get('slack_ref', 0.0))
        self.narrow_pad = float(o.get('narrow_pad', 0.0))
        self.narrow_speed = min(float(o.get('narrow_speed', 1.0)), self.speed_max)
        self.narrow_pts = max(1, int(round(float(o.get('narrow_window_m', 1.0)) / mean_ds)))
        self.ramp_in_narrow_pts = int(round(float(o.get('ramp_in_narrow_m', 0.0)) / mean_ds))
        self.narrow_gate = float(o.get('narrow_gate', 0.25))
        self.obs_hold_pts = int(round(float(o.get('hold_m', 0.0)) / mean_ds))
        self.tight_slack = float(o.get('tight_slack', 0.0))
        self.obs_cells = {}
        self.offset_full = np.zeros(self.n_path)
        self.speed_cap_full = np.full(self.n_path, self.speed_max)
        self.avoiding = False
        self.obs_count = 0
        self.last_obs_log = 0.0

        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.cmd_pub = self.create_publisher(Twist, topics.get('cmd_vel', '/cmd_vel'), 10)
        self.path_pub = self.create_publisher(Path, '/race_path', LATCHED)
        self.local_pub = self.create_publisher(Path, '/local_path', 10)
        self.obs_pub = self.create_publisher(Marker, '/obstacles', 10)
        self.create_subscription(LaserScan, topics.get('scan', '/scan'), self.on_scan, SENSOR)
        self.create_subscription(Bool, '/race/estop', self.on_estop, 10)
        self.odom_topic = bundle['odom_topic']
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, SENSOR)
        self.create_subscription(TFMessage, '/tf', self.on_tf, SENSOR)

        self.status_type = None
        self.status = None
        self.status_count = 0
        st = topics.get('limo_status', '/limo_status')
        try:
            from rosidl_runtime_py.utilities import get_message
            names = dict(self.get_topic_names_and_types())
            if st in names:
                self.status_type = names[st][0]
                self.create_subscription(get_message(self.status_type), st,
                                         self.on_status, SENSOR)
        except Exception:
            self.status_type = None

        self.gt = None
        self.gt_count = 0
        self.T_map_gt = bundle.get('T_map_gt')
        if args.sim and args.gt_topic:
            self.create_subscription(Odometry, args.gt_topic, self.on_gt, SENSOR)

        self.scan = None
        self.scan_count = 0
        self.scan_t0 = None
        self.odom = None
        self.odom_count = 0
        self.v_meas = 0.0
        self.lidar_x = float(cfg.get('body', {}).get('lidar_x_m', 0.124))
        self.lidar_y = 0.0
        self.lidar_from_tf = False
        self.tf_watch = {}
        for pair in (('odom', 'base_link'), ('map', 'odom')):
            self.tf_watch[pair] = {'count': 0, 'last': None, 'bad': 0}

        self.state = 'wait'
        self.estop = False
        self.started = False
        self.start_time = None
        self.lap_count = 0
        self.lap_start = None
        self.progress = 0
        self.nearest_idx = 0
        self.initialized = False
        self.kappa_prev = 0.0
        self.lat_i = 0.0
        self.last_ctl = None
        self.stopped_since = None
        self.last_progress_t = None
        self.rows = []
        self.laps = []
        self.loc_err = []
        self.lat_abs = []
        self.lap_lat_abs = []
        self.events = []
        self.finished = False
        self.exit_reason = None
        self.kb = Keyboard(args.yes)
        self.kb.start()
        self.publish_path()
        self.timer = self.create_timer(1.0 / self.rate_hz, self.control_step)

    def log(self, msg):
        print(msg, flush=True)
        self.events.append({'t': self.run_time(), 'msg': msg})

    def run_time(self):
        return 0.0 if self.start_time is None else time.time() - self.start_time

    def on_odom(self, msg):
        self.odom = msg
        self.odom_count += 1
        self.v_meas = float(msg.twist.twist.linear.x)

    def on_gt(self, msg):
        p = msg.pose.pose.position
        self.gt = [float(p.x), float(p.y), float(rl.yaw_from_quat(msg.pose.pose.orientation))]
        self.gt_count += 1

    def on_status(self, msg):
        self.status = msg
        self.status_count += 1

    def on_estop(self, msg):
        if bool(msg.data) != self.estop:
            self.estop = bool(msg.data)
            self.log('estop %s from /race/estop' % ('ENGAGED' if self.estop else 'released'))

    def on_tf(self, msg):
        for tr in msg.transforms:
            key = (tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/'))
            rec = self.tf_watch.get(key)
            if rec is None:
                continue
            stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            rec['count'] += 1
            if rec['last'] is not None and stamp <= rec['last'] - 1e-9:
                rec['bad'] += 1
            rec['last'] = stamp

    def map_pose(self):
        try:
            tr = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None, None
        t = tr.transform.translation
        pose = [float(t.x), float(t.y), float(rl.yaw_from_quat(tr.transform.rotation))]
        stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        return pose, max(0.0, now - stamp)

    def resolve_lidar(self):
        if self.scan is None:
            return
        frame = self.scan.header.frame_id.lstrip('/')
        if not frame:
            return
        try:
            tr = self.buf.lookup_transform('base_link', frame, rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            return
        self.lidar_x = float(tr.transform.translation.x)
        self.lidar_y = float(tr.transform.translation.y)
        self.lidar_from_tf = True
        self.log('lidar frame "%s" at base_link + (%.4f, %.4f) m from /tf_static'
                 % (frame, self.lidar_x, self.lidar_y))

    def on_scan(self, msg):
        self.scan = msg
        self.scan_count += 1
        if self.scan_t0 is None:
            self.scan_t0 = time.time()
        if not self.lidar_from_tf:
            self.resolve_lidar()
        if not self.initialized or self.state not in ('run',):
            return
        if not self.avoid_enable:
            return
        now = time.time()
        pose = self.pose
        r = np.asarray(msg.ranges, dtype=np.float64)
        ang = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, self.obs_range))
        if np.any(ok):
            c, s = math.cos(pose[2]), math.sin(pose[2])
            lx = pose[0] + c * self.lidar_x - s * self.lidar_y
            ly = pose[1] + s * self.lidar_x + c * self.lidar_y
            a = pose[2] + ang[ok]
            rr = r[ok]
            px = lx + rr * np.cos(a)
            py = ly + rr * np.sin(a)
            clr = self.field.clearance(px, py)
            sel = clr > self.wall_ignore
            if self.use_ray_shortfall:
                r_pred = rl.map_ray_lengths(self.field, lx, ly, a,
                                            min(msg.range_max, self.obs_range) + 0.5,
                                            self.obs_ray_step)
                sel = sel & (rr < r_pred - self.obs_shortfall)
            cell = self.obs_cell
            for cx, cy in zip(np.round(px[sel] / cell).astype(int),
                              np.round(py[sel] / cell).astype(int)):
                key = (int(cx), int(cy))
                self.obs_cells[key] = (now, self.obs_cells.get(key, (now, 0))[1] + 1)
        self.obs_cells = {k: v for k, v in self.obs_cells.items()
                          if now - v[0] < self.obs_memory}
        good = [k for k, v in self.obs_cells.items() if v[1] >= self.obs_min_hits]
        obs = np.array(good, dtype=np.float64) * self.obs_cell if good else np.zeros((0, 2))
        self.obs_count = len(obs)
        if len(obs) > self.obs_max_cells:
            if not self.obs_untrusted:
                self.log('%d obstacle cells is over the %d cell trust limit - the map or the '
                         'pose must be off. Freezing the current offsets and capping speed at '
                         '%.2f m/s.' % (len(obs), self.obs_max_cells, self.obs_untrusted_speed))
            self.obs_untrusted = True
            self.speed_cap_full[:] = self.obs_untrusted_speed
            self.publish_local(np.arange(0), np.zeros(0), obs)
            return
        if self.obs_untrusted:
            self.log('obstacle cells back under the trust limit (%d), avoidance re-enabled'
                     % len(obs))
        self.obs_untrusted = False
        if len(obs) and now - self.last_obs_log > 2.0:
            self.last_obs_log = now
            dd = np.hypot(obs[:, 0] - pose[0], obs[:, 1] - pose[1])
            self.log('obstacle cells %d, nearest %.2f m' % (len(obs), dd.min()))
        idxs, off, info, cap = rl.avoid_offsets(
            obs, self.path_xy, self.path_normals, self.left_b, self.right_b,
            self.nearest_idx, 5, self.n_ahead, self.obs_need, self.wall_margin,
            self.body_half, self.ramp_in_pts, self.ramp_out_pts, self.offset_full,
            self.gap_pts, self.lat_pts, self.avoid_slack, self.obs_need_max,
            self.avoid_slack_ref, self.avoid_speed_min, self.avoid_speed,
            self.obs_need_reserve, self.obs_detect_pad, self.narrow_pad,
            self.narrow_speed, self.narrow_pts, self.ramp_in_narrow_pts,
            self.narrow_gate, self.obs_hold_pts, self.tight_slack)
        self.offset_full[:] = 0.0
        self.offset_full[idxs] = off
        self.speed_cap_full[:] = self.speed_max
        self.speed_cap_full[idxs] = np.minimum(cap, self.speed_max)
        active = bool(np.any(np.abs(off) > 0.02))
        if active and not self.avoiding:
            for ia, ib, oo, feasible, dbg in info:
                self.log('obstacle on path idx %d-%d: pass %s, offset %+.2f m, feasible=%s'
                         % (ia, ib, 'left' if oo > 0 else 'right', oo, feasible))
        if not active and self.avoiding:
            self.log('obstacle passed, back to the global path')
        self.avoiding = active
        self.publish_local(idxs, off, obs)

    def publish_path(self):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for i in range(self.n_path):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(self.path_xy[i, 0])
            ps.pose.position.y = float(self.path_xy[i, 1])
            _, _, qz, qw = rl.yaw_to_quat(float(self.path_heading[i]))
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            msg.poses.append(ps)
        msg.poses.append(msg.poses[0])
        self.path_pub.publish(msg)

    def publish_local(self, idxs, off, obs):
        stamp = self.get_clock().now().to_msg()
        lp = Path()
        lp.header.frame_id = 'map'
        lp.header.stamp = stamp
        for i, oo in zip(idxs, off):
            ps = PoseStamped()
            ps.header = lp.header
            ps.pose.position.x = float(self.path_xy[i, 0] + self.path_normals[i, 0] * oo)
            ps.pose.position.y = float(self.path_xy[i, 1] + self.path_normals[i, 1] * oo)
            ps.pose.orientation.w = 1.0
            lp.poses.append(ps)
        self.local_pub.publish(lp)
        mk = Marker()
        mk.header.frame_id = 'map'
        mk.header.stamp = stamp
        mk.ns = 'obstacles'
        mk.id = 0
        mk.type = Marker.POINTS
        mk.action = Marker.ADD
        mk.scale.x = 0.06
        mk.scale.y = 0.06
        mk.color.r = 1.0
        mk.color.a = 1.0
        mk.pose.orientation.w = 1.0
        for ox, oy in obs:
            mk.points.append(Point(x=float(ox), y=float(oy), z=0.1))
        self.obs_pub.publish(mk)

    def halt(self, n=1):
        for _ in range(n):
            self.cmd_pub.publish(Twist())

    def scan_hz(self):
        if self.scan_t0 is None or self.scan_count < 2:
            return 0.0
        dt = time.time() - self.scan_t0
        return (self.scan_count - 1) / dt if dt > 0 else 0.0

    def selfcheck(self):
        fails = []
        notes = []
        want_hz = float(self.sck.get('scan_min_hz', 5.0))
        hz = self.scan_hz()
        if self.scan is None:
            fails.append('no /scan message at all')
        elif hz < want_hz:
            fails.append('/scan at %.1f Hz, under the %.1f Hz minimum' % (hz, want_hz))
        else:
            notes.append('/scan %.1f Hz, %d beams, %.1f deg span'
                         % (hz, len(self.scan.ranges),
                            math.degrees(self.scan.angle_max - self.scan.angle_min)))
        if not self.lidar_from_tf:
            notes.append('lidar mount not found in TF, using the config value x=%.3f m'
                         % self.lidar_x)
        if self.odom_count == 0:
            fails.append('no message on %s' % self.odom_topic)
        else:
            notes.append('%s %d messages' % (self.odom_topic, self.odom_count))
        pose, age = self.map_pose()
        max_age = float(self.sck.get('tf_max_age_s', 0.3))
        if pose is None:
            fails.append('no map -> base_link transform, localization is not running')
        elif age > max_age:
            fails.append('map -> base_link is %.3f s old, over the %.2f s limit' % (age, max_age))
        else:
            notes.append('map -> base_link fresh (%.3f s), pose (%.2f, %.2f, %.2f rad)'
                         % (age, pose[0], pose[1], pose[2]))
        for (par, chi), rec in sorted(self.tf_watch.items()):
            name = '%s -> %s' % (par, chi)
            if rec['bad']:
                fails.append('%s showed %d stamp regressions, more than one node is '
                             'publishing it' % (name, rec['bad']))
            elif rec['count'] == 0:
                notes.append('no %s seen on /tf yet' % name)
            else:
                notes.append('%s: %d messages, single publisher' % (name, rec['count']))
        want_status = bool(self.sck.get('require_limo_status', True)) and not self.session.sim
        want_mode = self.cfg.get('limo_status', {}).get('ackermann_motion_mode', 1)
        if self.session.sim:
            notes.append('sim: motion_mode and battery checks skipped')
        elif self.status is None:
            msg = 'no %s message, cannot confirm Ackermann mode or battery' % \
                  self.cfg.get('topics', {}).get('limo_status', '/limo_status')
            (fails if want_status else notes).append(msg)
        else:
            mm = getattr(self.status, 'motion_mode', None)
            if mm != want_mode:
                fails.append('motion_mode=%s, Ackermann is %s' % (mm, want_mode))
            else:
                notes.append('motion_mode=%s (Ackermann)' % mm)
            bv = getattr(self.status, 'battery_voltage', None)
            bmin = float(self.sck.get('battery_min_v', 10.0))
            if bv is not None:
                if float(bv) < bmin:
                    fails.append('battery %.2f V under the %.2f V minimum' % (float(bv), bmin))
                else:
                    notes.append('battery %.2f V' % float(bv))
            ec = getattr(self.status, 'error_code', None)
            if ec:
                fails.append('limo_status error_code=%s' % ec)
        cov = self.localization_cov()
        if cov is not None:
            cxy = float(self.sck.get('cov_xy_max', 0.25))
            caa = float(self.sck.get('cov_yaw_max', 0.20))
            if cov[0] > cxy or cov[1] > cxy:
                fails.append('localization position covariance (%.4f, %.4f) over %.2f'
                             % (cov[0], cov[1], cxy))
            elif cov[2] > caa:
                fails.append('localization yaw covariance %.4f over %.2f' % (cov[2], caa))
            else:
                notes.append('localization covariance xx %.4f yy %.4f aa %.4f'
                             % (cov[0], cov[1], cov[2]))
        else:
            notes.append('no /amcl_pose covariance available (Cartographer publishes none)')
        if pose is not None:
            clr = self.field.clearance_at(pose[0], pose[1])
            if clr < self.body_half:
                fails.append('the robot sits %.3f m from the nearest wall cell, under the '
                             '%.3f m body half-width' % (clr, self.body_half))
            else:
                notes.append('wall clearance at the start pose %.3f m' % clr)
            d = np.hypot(self.path_xy[:, 0] - pose[0], self.path_xy[:, 1] - pose[1])
            notes.append('%.3f m from the global path' % float(d.min()))
        return fails, notes

    def localization_cov(self):
        if not hasattr(self, '_amcl_sub'):
            from geometry_msgs.msg import PoseWithCovarianceStamped
            self._amcl_cov = None
            self._amcl_sub = self.create_subscription(
                PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, LATCHED)
        return self._amcl_cov

    def _on_amcl(self, msg):
        c = msg.pose.covariance
        self._amcl_cov = (float(c[0]), float(c[7]), float(c[35]))

    def find_nearest(self, pose, globally=False):
        if globally:
            d = np.hypot(self.path_xy[:, 0] - pose[0], self.path_xy[:, 1] - pose[1])
            return int(np.argmin(d))
        window = 40
        lo = self.nearest_idx - window
        idxs = (np.arange(lo, lo + 2 * window) % self.n_path)
        d = np.hypot(self.path_xy[idxs, 0] - pose[0], self.path_xy[idxs, 1] - pose[1])
        return int(idxs[int(np.argmin(d))])

    def target_index(self, start_idx, lookahead):
        target_s = (self.path_s[start_idx] + lookahead) % self.path_len
        return int(np.searchsorted(self.path_s, target_s) % self.n_path)

    def min_speed_over_arc(self, a, b):
        if b >= a:
            return float(self.path_speed[a:b + 1].min())
        return float(np.concatenate([self.path_speed[a:], self.path_speed[:b + 1]]).min())

    def handle_keys(self):
        for line in self.kb.take():
            if line in ('go', 'g', 'start'):
                if not self.started:
                    self.started = True
                    self.log('GO')
            elif line in ('e', 'estop', 'stop'):
                self.estop = not self.estop
                self.log('estop %s from the keyboard' % ('ENGAGED' if self.estop else 'released'))
            elif line in ('q', 'quit'):
                self.exit_reason = 'operator quit'
                self.finished = True

    def control_step(self):
        self.handle_keys()
        if self.finished:
            self.halt()
            return
        pose, age = self.map_pose()
        self.pose = pose
        now = time.time()

        if not self.initialized:
            if pose is None:
                self.halt()
                return
            fails, notes = self.selfcheck()
            if self.settle_pending(now):
                self.halt()
                return
            self.selfcheck_result = {'fails': fails, 'notes': notes}
            bar = '=' * 72
            print('')
            print(bar)
            print('  SELF CHECK')
            for n in notes:
                print('    ok    %s' % n)
            for fl in fails:
                print('    FAIL  %s' % fl)
            print(bar)
            if fails and not self.args.force:
                print('  REFUSING TO START - fix the above, or pass --force to override')
                print(bar)
                self.exit_reason = 'self check failed: %s' % '; '.join(fails)
                self.finished = True
                return
            if fails:
                self.log('--force: starting with %d failed checks' % len(fails))
            self.nearest_idx = self.find_nearest(pose, globally=True)
            self.start_idx = self.nearest_idx
            self.initialized = True
            self.progress = 0
            self.start_time = now
            self.lap_start = now
            self.last_progress_t = now
            self.lap_lat_abs = []
            print('')
            print('  path %d points, %.2f m, speed %.2f..%.2f m/s, mode %s (v<=%.2f, a_lat<=%.2f)'
                  % (self.n_path, self.path_len, self.path_speed.min(), self.path_speed.max(),
                     self.args.mode, self.speed_max, self.a_lat_mode))
            print('  start index %d, laps to run %s' % (self.start_idx, self.args.laps or 'until stopped'))
            if self.args.yes:
                self.started = True
                print('  --yes: starting immediately')
            else:
                print('  type  go  then Enter to start.  e = estop toggle,  q = quit')
            print('')
            sys.stdout.flush()
            return

        if not self.started or self.estop:
            self.state = 'estop' if self.estop else 'wait'
            self.halt()
            self.record(pose, age, 0.0, 0.0, 0.0, 0.0)
            return

        if pose is None or age is None or age > self.tf_stop:
            self.state = 'tf_lost'
            self.halt()
            self.kappa_prev = 0.0
            self.lat_i = 0.0
            if now - getattr(self, '_tf_log', 0.0) > 1.0:
                self._tf_log = now
                self.log('map -> base_link %s, holding stop'
                         % ('missing' if age is None else 'is %.2f s old' % age))
            self.record(pose, age, 0.0, 0.0, 0.0, 0.0)
            self.check_stall(now, 0.0)
            return

        idx = self.find_nearest(pose)
        d = (idx - self.nearest_idx) % self.n_path
        if d > self.n_path // 2:
            d -= self.n_path
        self.progress += d
        self.nearest_idx = idx
        if self.progress >= self.n_path:
            self.progress -= self.n_path
            self.lap_count += 1
            lap_t = now - self.lap_start
            worst = max(self.lap_lat_abs) if self.lap_lat_abs else float('nan')
            self.laps.append({'lap': self.lap_count, 'time_s': lap_t,
                              'max_abs_lat_err_m': worst,
                              'mean_abs_lat_err_m': diaglib.mean(self.lap_lat_abs)})
            self.log('lap %d: %.2f s, max |lateral error| %.3f m'
                     % (self.lap_count, lap_t, worst))
            self.lap_start = now
            self.lap_lat_abs = []
            if self.args.laps and self.lap_count >= self.args.laps:
                self.exit_reason = 'completed %d laps' % self.lap_count
                self.finished = True
                self.halt()
                return

        nrm = self.path_normals[idx]
        lat_err = float((pose[0] - self.path_xy[idx, 0]) * nrm[0] +
                        (pose[1] - self.path_xy[idx, 1]) * nrm[1])
        head_err = rl.wrap(pose[2] - float(self.path_heading[idx]))
        self.lat_abs.append(abs(lat_err))
        self.lap_lat_abs.append(abs(lat_err))

        dt = 1.0 / self.rate_hz if self.last_ctl is None else max(1e-3, now - self.last_ctl)
        self.last_ctl = now

        speed_est = max(float(self.path_speed[idx]), self.v_min)
        lookahead = self.ld_base + self.ld_gain * speed_est
        tgt = self.target_index(idx, lookahead)
        tx = self.path_xy[tgt, 0] + self.path_normals[tgt, 0] * self.offset_full[tgt]
        ty = self.path_xy[tgt, 1] + self.path_normals[tgt, 1] * self.offset_full[tgt]
        if self.field.clearance_at(tx, ty) < 0.5 * self.body_half:
            tx = float(self.path_xy[tgt, 0])
            ty = float(self.path_xy[tgt, 1])
            if now - getattr(self, '_tgt_log', 0.0) > 1.0:
                self._tgt_log = now
                self.log('lookahead target at idx %d sits in a wall cell, falling back to '
                         'the global path point' % tgt)
        dx, dy = tx - pose[0], ty - pose[1]
        local_x = math.cos(-pose[2]) * dx - math.sin(-pose[2]) * dy
        local_y = math.sin(-pose[2]) * dx + math.cos(-pose[2]) * dy
        ld2 = local_x * local_x + local_y * local_y
        kappa_pp = 0.0 if ld2 < 1e-6 else 2.0 * local_y / ld2

        v_cmd = min(self.min_speed_over_arc(idx, tgt), self.speed_max)
        if self.avoiding or self.obs_untrusted:
            v_cmd = min(v_cmd, self.avoid_speed, float(self.speed_cap_full[idx]))
        slowed = False
        if age > self.tf_slow:
            v_cmd *= self.tf_slow_factor
            slowed = True
        v_cmd = max(v_cmd, self.v_min) * self.v_gain

        if v_cmd > self.v_min * 1.01 and not self.estop:
            target_off = self.offset_full[idx]
            self.lat_i += -self.lat_i_gain * (lat_err - target_off) * dt
            self.lat_i -= self.lat_i * (dt / max(self.lat_i_leak, 1e-3))
            self.lat_i = max(-self.lat_i_clamp, min(self.lat_i_clamp, self.lat_i))
        else:
            self.lat_i = 0.0

        kappa = kappa_pp + self.lat_i
        kappa = max(-self.kappa_max, min(self.kappa_max, kappa))
        max_step = self.kappa_rate * dt
        kappa = max(self.kappa_prev - max_step, min(self.kappa_prev + max_step, kappa))
        self.kappa_prev = kappa

        out = Twist()
        out.linear.x = float(v_cmd)
        out.angular.z = float(kappa * v_cmd)
        self.cmd_pub.publish(out)
        self.state = 'slow_tf' if slowed else 'run'
        self.record(pose, age, lat_err, head_err, kappa, v_cmd, kappa_pp)
        self.check_stall(now, v_cmd)

    def settle_pending(self, now):
        if not hasattr(self, '_settle_t0'):
            self._settle_t0 = now
        return (now - self._settle_t0) < float(self.sck.get('settle_s', 3.0))

    def check_stall(self, now, v_cmd):
        moving = abs(self.v_meas) > 0.03 or v_cmd > self.v_min * 1.01
        if moving:
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = now
        elif now - self.stopped_since > 5.0 and not getattr(self, '_warned_5s', False):
            self._warned_5s = True
            self.log('WARNING: standing still for more than 5 s - a real run would be '
                     'judged as not fully autonomous')
        if self.args.stall_timeout and self.last_progress_t is not None:
            if abs(self.v_meas) > 0.03:
                self.last_progress_t = now
            elif now - self.last_progress_t > self.args.stall_timeout:
                self.exit_reason = ('stalled: no movement for %.0f s'
                                    % self.args.stall_timeout)
                self.log(self.exit_reason)
                self.finished = True
        if self.args.duration and self.start_time and now - self.start_time > self.args.duration:
            self.exit_reason = 'duration %.0f s reached' % self.args.duration
            self.finished = True

    def record(self, pose, age, lat_err, head_err, kappa, v_cmd, kappa_pp=0.0):
        gx = gy = gyaw = err = eyaw = None
        if self.gt is not None and self.T_map_gt is not None and pose is not None:
            g = rl.se2_compose(self.T_map_gt, self.gt)
            gx, gy, gyaw = g
            err = math.hypot(pose[0] - gx, pose[1] - gy)
            eyaw = rl.wrap(pose[2] - gyaw)
            self.loc_err.append((err, abs(eyaw)))
        self.rows.append({
            't': round(self.run_time(), 4), 'lap': self.lap_count, 'mode': self.args.mode,
            'state': self.state,
            'map_x': None if pose is None else round(pose[0], 4),
            'map_y': None if pose is None else round(pose[1], 4),
            'map_yaw': None if pose is None else round(pose[2], 5),
            'tf_age': None if age is None else round(age, 4),
            'idx': self.nearest_idx, 'lat_err': round(lat_err, 5),
            'head_err': round(head_err, 5), 'kappa_cmd': round(kappa, 5),
            'kappa_pp': round(kappa_pp, 5), 'lat_i': round(self.lat_i, 5),
            'v_cmd': round(v_cmd, 4), 'v_meas': round(self.v_meas, 4),
            'avoiding': int(self.avoiding), 'obs_cells': self.obs_count,
            'obs_offset': round(float(self.offset_full[self.nearest_idx]), 4),
            'speed_cap': round(float(self.speed_cap_full[self.nearest_idx]), 4),
            'gt_x': None if gx is None else round(gx, 4),
            'gt_y': None if gy is None else round(gy, 4),
            'gt_yaw': None if gyaw is None else round(gyaw, 5),
            'loc_err_m': None if err is None else round(err, 5),
            'loc_err_yaw': None if eyaw is None else round(eyaw, 5),
        })


def load_bundle(session, args):
    cfg = session.cfg
    map_dir = os.path.join(MAPS_DIR, args.map_name)
    npz = args.path_npz or os.path.join(map_dir, 'global_path.npz')
    map_yaml = args.map_yaml or os.path.join(map_dir, 'map.yaml')
    if not os.path.isfile(npz):
        print('no global path at %s - run precompute_real.py first' % npz)
        return None
    if not os.path.isfile(map_yaml):
        print('no map at %s' % map_yaml)
        return None
    data, meta = rl.load_global_path(npz)
    print('global path %s' % npz)
    print('  built %s from map %s' % (meta.get('created'), meta.get('map_name')))
    print('  verdict %s, seed %s, points %s, kappa cap %s'
          % (meta.get('verdict'), meta.get('seed'), meta.get('points'), meta.get('kappa_cap')))
    if meta.get('warnings'):
        print('  WARNINGS from the path build: %s' % meta['warnings'])
    free, occ, res, origin, image_path = rl.load_map(map_yaml)
    try:
        now_hash = rl.file_sha256(image_path)
        if meta.get('map_sha256') and now_hash != meta['map_sha256']:
            print('  WARNING: the map image changed since the path was built')
            print('           path was built against %s' % meta['map_sha256'][:16])
            print('           the map on disk is now  %s' % now_hash[:16])
    except OSError:
        pass
    drivable = rl.drivable_mask(
        free, occ, res, origin, None,
        hole_fill_max_m2=float(cfg.get('race', {}).get('map', {}).get('hole_fill_max_m2', 1.2)))
    field = rl.WallField(drivable, res, origin, max_dist=4.0)
    out = {k: np.asarray(v, dtype=np.float64) for k, v in data.items()}
    out['meta'] = meta
    out['field'] = field
    T_map_gt = None
    sp = os.path.join(map_dir, 'start_pose.yaml')
    if args.sim and os.path.isfile(sp):
        with open(sp) as fh:
            d = yaml.safe_load(fh) or {}
        st = (d.get('mapping_start') or {})
        mp, od = st.get('map'), st.get('odom')
        if mp and od:
            T_map_gt = rl.se2_compose([float(mp[0]), float(mp[1]), float(mp[2])],
                                      rl.se2_inverse([float(od[0]), float(od[1]), float(od[2])]))
            print('  sim: ground-truth frame -> map transform (%.3f, %.3f, %.3f rad) '
                  'from start_pose.yaml' % tuple(T_map_gt))
        else:
            print('  sim: start_pose.yaml has no mapping_start pair, localization error '
                  'cannot be computed')
    out['T_map_gt'] = T_map_gt
    return out


def main():
    ap = diaglib.base_parser('race on the map with lidar localization, no world file')
    ap.add_argument('--mode', choices=['q1', 'q2', 'q3'], default='q1')
    ap.add_argument('--map-name', default='track_real')
    ap.add_argument('--map-yaml', default=None)
    ap.add_argument('--path-npz', default=None)
    ap.add_argument('--laps', type=int, default=0, help='stop after this many laps (0 = never)')
    ap.add_argument('--duration', type=float, default=None, help='stop after this many seconds')
    ap.add_argument('--stall-timeout', type=float, default=0.0,
                    help='end the run when the robot has not moved for this long')
    ap.add_argument('--force', action='store_true', help='start even when the self check fails')
    ap.add_argument('--no-avoid', action='store_true', help='disable obstacle avoidance')
    ap.add_argument('--odom-topic', default=None, help='odometry topic for the measured speed')
    ap.add_argument('--gt-topic', default='/odom',
                    help='sim only: ground-truth pose topic for the localization error log')
    args = ap.parse_args()
    if args.timeout is None:
        args.timeout = 900.0
    session = diaglib.Session(args, 'race_node_real --mode %s' % args.mode)

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    probe = rclpy.create_node('race_node_real_probe')
    if session.sim:
        probe.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    t_end = time.time() + 4.0
    while time.time() < t_end:
        rclpy.spin_once(probe, timeout_sec=0.2)
    topics = session.cfg.get('topics', {})
    odom_topic = args.odom_topic
    if odom_topic is None:
        want = topics.get('odom_filtered', '/odom/filtered')
        odom_topic = diaglib.find_topic_of_type(probe, 'nav_msgs/msg/Odometry', (want,)) \
            or topics.get('odom', '/odom')
        if odom_topic != want:
            print('%s is not published, measured speed comes from %s' % (want, odom_topic))
    probe.destroy_node()

    bundle = load_bundle(session, args)
    if bundle is None:
        rclpy.shutdown()
        return 2
    bundle['odom_topic'] = odom_topic

    node = RaceNodeReal(session, args, bundle)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
            if session.expired():
                node.exit_reason = 'overall timeout %.0f s' % session.timeout
                node.log(node.exit_reason)
                break
    except KeyboardInterrupt:
        node.exit_reason = 'Ctrl+C'
    except Exception as exc:
        node.exit_reason = '%s: %s' % (type(exc).__name__, exc)
        print('ERROR: %s' % node.exit_reason)
    finally:
        try:
            for _ in range(10):
                node.halt()
                rclpy.spin_once(node, timeout_sec=0.005)
                time.sleep(0.01)
        except Exception:
            pass
        report = summarize(session, args, node)
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
    print('')
    print('run ended: %s' % (report.get('exit_reason') or 'unknown'))
    print('laps %d, wrote %s' % (report['lap_count'], session.logdir))
    return 0 if report['lap_count'] > 0 or report.get('selfcheck_ok') else 1


def summarize(session, args, node):
    loc_err = [e for e, _ in node.loc_err]
    loc_yaw = [y for _, y in node.loc_err]
    sc = getattr(node, 'selfcheck_result', {'fails': ['never reached the self check'], 'notes': []})
    report = {
        'model': session.model, 'hostname': session.host, 'config': session.cfg_path,
        'date': time.strftime('%Y-%m-%dT%H:%M:%S'), 'sim': session.sim, 'mode': args.mode,
        'map_name': args.map_name, 'path_meta': node.meta,
        'exit_reason': node.exit_reason, 'run_time_s': node.run_time(),
        'lap_count': node.lap_count, 'laps': node.laps,
        'laps_requested': args.laps,
        'selfcheck': sc, 'selfcheck_ok': not sc['fails'], 'forced': bool(args.force),
        'speed_max': node.speed_max, 'a_lat_max': node.a_lat_mode,
        'avoid_enable': node.avoid_enable,
        'obs_untrusted_at_end': node.obs_untrusted,
        'obs_max_cells': node.obs_max_cells,
        'lat_err_max_m': max(node.lat_abs) if node.lat_abs else None,
        'lat_err_mean_m': diaglib.mean(node.lat_abs) if node.lat_abs else None,
        'loc_err_samples': len(loc_err),
        'loc_err_mean_m': diaglib.mean(loc_err) if loc_err else None,
        'loc_err_max_m': max(loc_err) if loc_err else None,
        'loc_err_yaw_mean_rad': diaglib.mean(loc_yaw) if loc_yaw else None,
        'loc_err_yaw_max_rad': max(loc_yaw) if loc_yaw else None,
        'tf_watch': {'%s -> %s' % k: v for k, v in node.tf_watch.items()},
        'scan_hz': node.scan_hz(), 'scan_count': node.scan_count,
        'odom_count': node.odom_count, 'odom_topic': node.odom_topic,
        'limo_status_count': node.status_count,
        'gt_count': node.gt_count, 'gt_topic': args.gt_topic if session.sim else None,
        'lidar_mount': {'x': node.lidar_x, 'y': node.lidar_y, 'from_tf': node.lidar_from_tf},
        'events': node.events,
        'samples': len(node.rows),
    }
    with open(session.path('race_raw.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=CSV_COLS, extrasaction='ignore')
        w.writeheader()
        for r in node.rows:
            w.writerow(r)
    with open(session.path('race_node_real.json'), 'w') as fh:
        json.dump(report, fh, indent=2, default=str)
    write_md(session, report)
    return report


def write_md(session, r):
    f = diaglib.fmt
    L = ['# race_node_real - %s @ %s, mode %s' % (r['model'], r['hostname'], r['mode']), '',
         '- date: %s' % r['date'],
         '- config: `%s`' % r['config'],
         '- sim: %s, map `%s`' % (r['sim'], r['map_name']),
         '- mode limits: v <= %s m/s, a_lat <= %s m/s2' % (f(r['speed_max'], 2), f(r['a_lat_max'], 2)),
         '- obstacle avoidance: %s' % ('on' if r['avoid_enable'] else 'off'),
         '- run time %s s, laps **%d** of %s requested'
         % (f(r['run_time_s'], 2), r['lap_count'], r['laps_requested'] or 'unlimited'),
         '- ended because: **%s**' % r['exit_reason'],
         '']
    L.append('## self check')
    L.append('')
    sc = r['selfcheck']
    for n in sc.get('notes', []):
        L.append('- ok: %s' % n)
    for fl in sc.get('fails', []):
        L.append('- **FAIL**: %s' % fl)
    if r['forced']:
        L.append('- started with `--force`')
    L.append('')
    L.append('## laps')
    L.append('')
    if r['laps']:
        L.append('| lap | time s | max abs lateral error m | mean abs lateral error m |')
        L.append('|---|---|---|---|')
        for lp in r['laps']:
            L.append('| %d | %s | %s | %s |'
                     % (lp['lap'], f(lp['time_s'], 2), f(lp['max_abs_lat_err_m'], 4),
                        f(lp['mean_abs_lat_err_m'], 4)))
    else:
        L.append('- no lap completed')
    L.append('')
    L.append('- whole run: max |lateral error| %s m, mean %s m'
             % (f(r['lat_err_max_m'], 4), f(r['lat_err_mean_m'], 4)))
    L.append('')
    L.append('## localization error against ground truth')
    L.append('')
    if r['loc_err_samples']:
        L.append('- %d samples from `%s`' % (r['loc_err_samples'], r['gt_topic']))
        L.append('- position error mean **%s m**, max **%s m**'
                 % (f(r['loc_err_mean_m'], 4), f(r['loc_err_max_m'], 4)))
        L.append('- heading error mean %s rad (%s deg), max %s rad (%s deg)'
                 % (f(r['loc_err_yaw_mean_rad'], 4),
                    f(math.degrees(r['loc_err_yaw_mean_rad'] or 0.0), 2),
                    f(r['loc_err_yaw_max_rad'], 4),
                    f(math.degrees(r['loc_err_yaw_max_rad'] or 0.0), 2)))
    else:
        L.append('- not measured (real robot, or no ground-truth topic)')
    L.append('')
    L.append('## inputs')
    L.append('')
    L.append('- /scan %s Hz, %s messages' % (f(r['scan_hz'], 1), r['scan_count']))
    L.append('- `%s` %s messages' % (r['odom_topic'], r['odom_count']))
    L.append('- /limo_status %s messages' % r['limo_status_count'])
    for name, rec in sorted((r.get('tf_watch') or {}).items()):
        L.append('- `%s`: %s messages, %s stamp regressions'
                 % (name, rec.get('count'), rec.get('bad')))
    lm = r['lidar_mount']
    L.append('- lidar mount x %s m, y %s m, %s'
             % (f(lm['x'], 4), f(lm['y'], 4),
                'from /tf_static' if lm['from_tf'] else 'from the config fallback'))
    L.append('')
    pm = r['path_meta'] or {}
    L.append('## global path')
    L.append('')
    for k in ('created', 'map_name', 'seed', 'points', 'kappa_cap', 'verdict', 'warnings',
              'map_sha256', 'build_seconds', 'fast'):
        if pm.get(k):
            L.append('- %s: `%s`' % (k, pm[k]))
    L.append('')
    if r['events']:
        L.append('## events')
        L.append('')
        for e in r['events'][:120]:
            L.append('- %7.2f s  %s' % (e['t'], e['msg']))
        if len(r['events']) > 120:
            L.append('- ... %d more' % (len(r['events']) - 120))
        L.append('')
    L.append('Raw samples: `race_raw.csv` (%d rows).' % r['samples'])
    L.append('')
    with open(session.path('race_node_real.md'), 'w') as fh:
        fh.write('\n'.join(L))


if __name__ == '__main__':
    sys.exit(main())
