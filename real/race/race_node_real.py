#!/usr/bin/env python3
import csv
import copy
from collections import deque
import json
import math
import os
import queue
import select
import signal
import sys
import threading
import time
import traceback

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'diag'))
import diaglib
import racelib as rl
import obstacles as ob

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from geometry_msgs.msg import Twist, PoseStamped, Point
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Empty
from visualization_msgs.msg import Marker
from tf2_msgs.msg import TFMessage
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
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
            'gt_x', 'gt_y', 'gt_yaw', 'loc_err_m', 'loc_err_yaw',
            'align_dx', 'align_dy', 'align_dyaw', 'align_q', 'yaw_sigma',
            'detect_range', 'n_tracks', 'n_static', 'n_dynamic', 'obs_clear',
            'wall_clear', 'dyn_action', 'dyn_clear', 'stuck_state', 'progress_m',
            'scan_ms', 'plan_ms', 'loop_dt', 'idx_jump',
            'plan_age', 'rtf', 'amcl_ms', 'scan_valid_frac', 'scan_below_min',
            'scan_near_m', 'body_wall_clr', 'relax_stage', 'stop_reasons']


class Keyboard(threading.Thread):
    def __init__(self, auto):
        super().__init__(daemon=True)
        self.lines = []
        self.lock = threading.Lock()
        self.auto = auto
        self.stopping = threading.Event()

    def run(self):
        # input() in a daemon can own stdin's buffered-reader lock when CPython
        # finalizes after SIGTERM, aborting the otherwise clean shutdown.
        try:
            fd = sys.stdin.fileno()
        except (AttributeError, ValueError, OSError):
            return
        pending = b''
        while not self.stopping.is_set():
            try:
                readable, _, _ = select.select([fd], [], [], .1)
                if not readable:
                    continue
                chunk = os.read(fd, 4096)
            except (ValueError, OSError):
                return
            if not chunk:
                return
            pending += chunk
            while b'\n' in pending:
                line, pending = pending.split(b'\n', 1)
                with self.lock:
                    self.lines.append(line.decode('utf-8',errors='ignore').strip().lower())
            if len(pending)>4096:
                pending=b''

    def stop(self):
        self.stopping.set()

    def take(self):
        with self.lock:
            out = self.lines
            self.lines = []
        return out


class PlanSnapshot(object):
    __slots__ = ('offset', 'cap', 'dyn', 'scan_t', 'pose_t', 'done_t', 'info',
                 'obs_pts', 'dynamic_obstacles', 'avoiding')

    def __init__(self, offset, cap, dyn, scan_t, pose_t, done_t, info,
                 obs_pts=None, dynamic_obstacles=()):
        self.obs_pts = np.array([] if obs_pts is None else obs_pts,
                                dtype=float).reshape(-1, 2).copy()
        self.obs_pts.setflags(write=False)
        offset.setflags(write=False)
        cap.setflags(write=False)
        self.offset = offset
        self.cap = cap
        self.dyn = dyn
        self.scan_t = scan_t
        self.pose_t = pose_t
        self.done_t = done_t
        self.info = info
        self.dynamic_obstacles = tuple(tuple(o) for o in dynamic_obstacles)
        self.avoiding = bool(np.any(np.abs(offset) > 0.02))


def build_snapshot(n_path, idxs, off, cap, speed_max, dyn, scan_t, pose_t,
                   done_t, info, obs_pts=None, dynamic_obstacles=()):
    new_off = np.zeros(n_path)
    new_cap = np.full(n_path, speed_max)
    if idxs is not None and len(idxs):
        new_off[idxs] = off
        new_cap[idxs] = np.minimum(cap, speed_max)
    return PlanSnapshot(new_off, new_cap, copy.deepcopy(dyn), scan_t, pose_t,
                        done_t, copy.deepcopy(info), obs_pts, dynamic_obstacles)


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def scan_to_map(lx, ly, lyaw, angles, ranges):
    a = lyaw + angles
    return lx + ranges * np.cos(a), ly + ranges * np.sin(a)


def reverse_steer(obstacle_side, rev_kappa):
    kappa = rev_kappa if obstacle_side > 0.0 else -rev_kappa
    curv = 'left' if kappa > 0.0 else 'right'
    yaw = 'right' if kappa > 0.0 else 'left'
    return kappa, curv, yaw


def reverse_allowed(mode, cli_flag):
    if not cli_flag:
        return False
    return mode in ('q1', 'q2', 'q3')


def reverse_gate(forward_exhausted, escape_impossible, standstill_s, threshold_s,
                 used_m, budget_m):
    why = []
    if not forward_exhausted:
        why.append('forward recovery not exhausted')
    if not escape_impossible:
        why.append('a forward escape still looks possible')
    if standstill_s < threshold_s:
        why.append('standstill %.1f s is under the %.1f s threshold'
                   % (standstill_s, threshold_s))
    if used_m >= budget_m:
        why.append('reverse budget %.2f m is spent' % budget_m)
    return (not why), '; '.join(why)


def reverse_distance(rear_clear, stop_dist, step_cap, used_m, budget_m):
    usable = rear_clear - stop_dist
    if usable <= 0.0:
        return 0.0
    left = max(0.0, budget_m - used_m)
    return max(0.0, min(usable, step_cap, left))


def integrate_arc(x, y, yaw, distance, kappa):
    turn = distance * kappa
    if abs(kappa) < 1e-9:
        return x + distance * math.cos(yaw), y + distance * math.sin(yaw), yaw
    return (x + (math.sin(yaw + turn) - math.sin(yaw)) / kappa,
            y - (math.cos(yaw + turn) - math.cos(yaw)) / kappa,
            rl.wrap(yaw + turn))


def target_trajectory(checker, pose, target, v, kappa0, horizon, require_reach=True,
                      v_target=None, accel=.6, deadline=None):
    # Match the fixed-target rejoin controller, including steering slew.
    x, y, yaw = pose
    if require_reach and math.hypot(target[0] - x, target[1] - y) > v * horizon + 0.03:
        return None
    kappa = kappa0
    dt = min(checker.dt, 0.05)
    traj = [(0.0, x, y, yaw)]
    for j in range(int(math.ceil(horizon / dt))):
        if deadline is not None and j%8==0 and time.monotonic()>=deadline:
            return None
        dx, dy = target[0] - x, target[1] - y
        d2 = dx * dx + dy * dy
        if d2 <= 0.03 ** 2 and require_reach:
            return traj
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        # The actual controller keeps commanding speed and selects another
        # target next tick. Never model an instantaneous stop at this target.
        pp = 0.0 if d2 < 1e-6 else 2.0 * ly / d2
        want = max(-checker.kappa_max, min(checker.kappa_max, pp))
        kappa = max(kappa - checker.kappa_rate * dt,
                    min(kappa + checker.kappa_rate * dt, want))
        if v_target is not None:
            v=max(v-accel*dt,min(v+accel*dt,v_target))
        x, y, yaw = integrate_arc(x, y, yaw, v * dt, kappa)
        traj.append(((j + 1) * dt, x, y, yaw))
    return traj if not require_reach or math.hypot(target[0] - x, target[1] - y) <= 0.03 else None


def trajectory_clearances(checker, traj, obs_pts, dynamic_obstacles=(), age=0.0):
    if not traj:
        return -1.0, -1.0
    return checker.clearances(traj, obs_pts, stride=1,
                              dynamic_obstacles=dynamic_obstacles, age=age)


def rejoin_path_clear(checker, pose, tgt_xy, obs_pts, v=0.3, kappa0=0.0,
                      horizon=9.0, dynamic_obstacles=(), age=0.0, deadline=None):
    traj = target_trajectory(checker, pose, tgt_xy, v, kappa0, horizon,
                             deadline=deadline)
    return trajectory_clearances(checker, traj, obs_pts, dynamic_obstacles, age)


def rejoin_is_safe(obs_clear, wall_clear, obs_margin, wall_margin,
                   cur_obs_clear=None, tol=0.02):
    if (math.isnan(obs_clear) or obs_clear <= 0. or not math.isfinite(wall_clear)
            or (cur_obs_clear is not None and
                (math.isnan(cur_obs_clear) or cur_obs_clear < 0.))):
        return False
    if obs_clear == float('inf'):
        obs_ok = True
    else:
        need = obs_margin
        if cur_obs_clear is not None and math.isfinite(cur_obs_clear):
            need = min(need, max(0.0, cur_obs_clear - tol))
        obs_ok = obs_clear >= need
    return bool(obs_ok and wall_clear >= wall_margin)


def rejoin_future_is_safe(checker, pose, target, obs_pts, speed, measured_speed,
                          kappa0, horizon, obs_margin, wall_margin, current_clear,
                          dynamic_obstacles=(), dynamic_margin=.18, age=0.,
                          accel=.6, deadline=None):
    """A reachable target must also have a safe continuation after reaching it."""
    trajectories = [
        target_trajectory(checker, pose, target, speed, kappa0, horizon,
                          require_reach=False, deadline=deadline),
        target_trajectory(checker, pose, target, abs(measured_speed), kappa0,
                          horizon, require_reach=False, v_target=speed,
                          accel=accel, deadline=deadline)]
    for trajectory in trajectories:
        if trajectory is None:
            return False
        oc, wc = trajectory_clearances(checker, trajectory, obs_pts)
        if not rejoin_is_safe(oc, wc, obs_margin, wall_margin,
                              cur_obs_clear=current_clear):
            return False
        if not ob.moving_trajectory_safety(trajectory, dynamic_obstacles,
                checker.length, checker.width, dynamic_margin, age)[0]:
            return False
    return deadline is None or time.monotonic() < deadline


def profile_rejoin_is_safe(checker, pose, offset, start_idx, speed, measured_speed,
                           kappa0, horizon, obs_pts, obs_margin, wall_margin,
                           current_clear, dynamic_obstacles=(), dynamic_margin=.18,
                           age=0., accel=.6, avoiding=False, deadline=None):
    """Verify recovery along the complete offset route, with no integral term."""
    if offset is None or speed<=0. or not all(math.isfinite(float(v)) for v in
            (*pose,speed,measured_speed,kappa0,horizon,age,accel)):
        return False
    for initial,limited in ((speed,False),(abs(measured_speed),True)):
        trajectory=checker.rollout_fast(pose,initial,kappa0,offset,horizon=horizon,
            start_idx=start_idx,deadline=deadline,v_target=speed if limited else None,
            accel=accel,lookahead_speed=max(speed,abs(measured_speed)),
            avoiding=avoiding,integral_enabled=False)
        if trajectory is None:
            return False
        oc,wc=trajectory_clearances(checker,trajectory,obs_pts)
        if not rejoin_is_safe(oc,wc,obs_margin,wall_margin,cur_obs_clear=current_clear):
            return False
        if not ob.moving_trajectory_safety(trajectory,dynamic_obstacles,
                checker.length,checker.width,dynamic_margin,age)[0]:
            return False
    return deadline is None or time.monotonic()<deadline


def plan_age_of(snap, now):
    if snap is None or snap.scan_t is None:
        return None
    return max(now-snap.scan_t,now-snap.pose_t if snap.pose_t is not None else float('inf'))


def resolve_speed(v_plan, v_min, v_gain, stop_reasons):
    if stop_reasons:
        return 0.0
    return max(v_plan, v_min) * v_gain


def decide_speed(st):
    required = ('v_arc','speed_max','plan_cap','v_min','v_gain','tf_age')
    if (any(not math.isfinite(float(st[k])) for k in required)
            or (st['dyn_cap'] is not None and not math.isfinite(float(st['dyn_cap'])))):
        return 0., ['nonfinite_input']
    reasons = []
    v = min(st['v_arc'], st['speed_max'])
    recovering = bool(st['rejoining']) and bool(st['rejoin_reachable'])
    if not recovering:
        v = min(v, st['plan_cap'])
        if st['plan_cap'] <= 1e-6:
            reasons.append('blocked')
    if st['dyn_cap'] is not None:
        v = min(v, st['dyn_cap'])
    if st['dyn_action'] == 'stop':
        reasons.append('dynamic_stop')
    if st['tf_age'] > st['tf_slow']:
        v *= st['tf_slow_factor']
    if st['tf_age'] > st['tf_stop']:
        reasons.append('sensor_stale')
    pa = st['plan_age']
    if pa is None:
        reasons.append('no_plan')
    elif pa > st['plan_stop_after']:
        reasons.append('plan_stale')
    elif pa > st['plan_slow_after']:
        v *= st['plan_slow_factor']
    if st['scan_age'] is not None and st['scan_age'] > st['scan_stop_after']:
        reasons.append('scan_stale')
    if st['rejoining']:
        v = min(v, st['rejoin_speed'])
        if not st['rejoin_reachable']:
            reasons.append('rejoin_blocked')
    if st['estop']:
        reasons.append('estop')
    if st['halted']:
        reasons.append('halted')
    speed = resolve_speed(v, st['v_min'], st['v_gain'], reasons)
    upper = st['speed_max']
    if not recovering:
        upper = min(upper, st['plan_cap'])
    if st['dyn_cap'] is not None:
        upper = min(upper, st['dyn_cap'])
    if st['rejoining']:
        upper = min(upper, st['rejoin_speed'])
    return float(max(0., min(speed, upper))), reasons


def finite_cmd(v, omega):
    if not (math.isfinite(v) and math.isfinite(omega)):
        return 0.0, 0.0, False
    return float(v), float(omega), True


def scan_is_usable(msg):
    # +inf is a valid no-return beam. NaN, -inf, zero and malformed geometry
    # cannot turn a blind lidar into an obstacle-free fresh plan.
    geometry=(msg.angle_min,msg.angle_max,msg.angle_increment,msg.range_min,msg.range_max)
    if (not all(math.isfinite(v) for v in geometry) or len(msg.ranges)<3
            or abs(msg.angle_increment)<1e-8 or msg.range_min<0.
            or msg.range_max<=msg.range_min):
        return False
    if abs(msg.angle_max-msg.angle_min-(len(msg.ranges)-1)*msg.angle_increment) > 2*abs(msg.angle_increment):
        return False
    values=np.asarray(msg.ranges)
    usable=np.isposinf(values) | (np.isfinite(values) & (values>msg.range_min)
                                 & (values<=msg.range_max))
    return bool(usable.mean()>=.2)


def vehicle_status_issues(status, received_t, now, cfg):
    check=cfg.get('race',{}).get('selfcheck',{})
    if status is None:
        return ['vehicle_status_missing'] if check.get('require_limo_status',True) else []
    issues=[]
    if received_t is None or now-received_t>1.:
        issues.append('vehicle_status_stale')
    if getattr(status,'motion_mode',None)!=cfg.get('limo_status',{}).get('ackermann_motion_mode',1):
        issues.append('wrong_motion_mode')
    if getattr(status,'error_code',0):
        issues.append('vehicle_error')
    battery=getattr(status,'battery_voltage',None)
    if battery is not None and (not math.isfinite(float(battery)) or
                               float(battery)<float(check.get('battery_min_v',10.))):
        issues.append('battery_untrusted')
    return issues


def effective_race_config(config, sim):
    cfg=copy.deepcopy(config)
    if sim:
        ctl=cfg.setdefault('race',{}).setdefault('control',{})
        # Pinned Gazebo adapter/model: center steering .42 rad, wheelbase .24m.
        limit=float(ctl.get('sim_kappa_max',1.8))
        if not math.isfinite(limit) or not 0.<limit<=math.tan(.42)/.24:
            raise ValueError('sim_kappa_max exceeds the simulator steering envelope')
        ctl['kappa_max']=min(float(ctl.get('kappa_max',2.)),limit)
    return cfg


class RaceNodeReal(Node):
    def __init__(self, session, args, bundle):
        cfg=effective_race_config(session.cfg,session.sim)
        super().__init__('race_node_real')
        if session.sim:
            self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.session = session
        self.args = args
        self.cb_control = MutuallyExclusiveCallbackGroup()
        self.cb_sensor = MutuallyExclusiveCallbackGroup()
        self.cb_plan = MutuallyExclusiveCallbackGroup()
        self.plan_lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.out_lock = threading.Lock()
        self.halted = False
        self.last_cmd = None
        self.last_scan_t = None
        self.scan_usable = None
        self.pending_scans = deque(maxlen=4)
        self.raw_scan_pending = deque(maxlen=4)
        self.raw_scan_snapshot = None
        self.raw_odom_pose = None
        self.raw_debug_queue = queue.Queue(maxsize=1)
        self.control_debug_queue = queue.Queue(maxsize=1)
        self.scan_tf_wait_s = 0.3
        self.stop_reasons = []
        self.nonfinite_blocked = 0
        self.cfg = cfg
        topics = cfg.get('topics', {})
        rc = cfg.get('race', {})
        ctl = rc.get('control', {})
        tfc = rc.get('tf', {})
        self.ocfg = rc.get('obstacles', {})
        self.sck = rc.get('selfcheck', {})
        mode = rc.get('modes', {}).get(args.mode, {})
        self.allow_reverse = reverse_allowed(args.mode,
                                            bool(getattr(args, 'allow_reverse', False)))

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

        o2 = rc.get('obs2', {})
        self.o2 = o2
        body_sim = bool(session.sim)
        self.body_len = float(cfg.get('body', {}).get(
            'sim_length_m' if body_sim else 'length_m', 0.322))
        self.body_wid = float(cfg.get('body', {}).get(
            'sim_width_m' if body_sim else 'width_m', 0.220))
        self.log_init = ('body footprint %.3f x %.3f m (%s)'
                         % (self.body_len, self.body_wid,
                            'simulator model' if body_sim else 'real vehicle'))
        self.aligner = ob.ScanAligner(self.field, o2.get('align', {}))
        self.tracker = ob.Tracker(o2.get('track', {}))
        self.planner = ob.AvoidPlanner(
            self.field, bundle, o2.get('plan', {}),
            {'length': self.body_len, 'width': self.body_wid})
        rcfg = o2.get('rollout', {})
        self.rollout_enable = bool(rcfg.get('enable', True))
        ctl_roll = dict(ctl)
        ctl_roll['lookahead_min'] = float(ctl.get('lookahead_min_m', 0.12))
        ctl_roll['avoid_control'] = dict(o2.get('avoid_control', {}))
        self.checker = ob.TrajectoryChecker(
            bundle, self.field, ctl_roll,
            {'length': self.body_len, 'width': self.body_wid}, rcfg)
        if self.rollout_enable:
            self.planner.attach_checker(self.checker)
        ac = o2.get('avoid_control', {})
        self.ld_min = float(ctl.get('lookahead_min_m', 0.12))
        self.ld_floor_enable = bool(ctl.get('lookahead_floor_enable', False))
        self.ld_floor = float(ctl.get('lookahead_floor_m', 0.35))
        rj = o2.get('rejoin', {})
        self.proj_back = int(rj.get('project_back_idx', 6))
        self.proj_fwd = int(rj.get('project_forward_idx', 46))
        self.rejoin_trigger = float(rj.get('trigger_lat_err_m', 0.35))
        self.rejoin_clear = float(rj.get('clear_lat_err_m', 0.15))
        self.rejoin_clear_heading = float(rj.get('clear_heading_err_rad', .25))
        self.rejoin_speed = float(rj.get('speed_mps', 0.3))
        self.rejoin_ld = float(rj.get('lookahead_m', 0.22))
        self.rejoin_search_m = float(rj.get('search_ahead_m', 3.0))
        self.rejoin_horizon = float(rj.get('rollout_horizon_s', 5.0))
        self.rejoin_margin = float(rj.get('footprint_clear_m', 0.03))
        self.rejoin_obs_margin = float(rj.get('obstacle_clear_m', 0.10))
        self.rejoin_rejects = 0
        self.rejoin_rejects_total = 0
        self.rejoin_obs_pts = np.empty((0, 2))
        self.rejoin_snap_off = None
        self.body_obs_clr = float('inf')
        self.rejoin_state = 'off'
        self.rejoin_armed = False
        self.rejoin_block_s = float(rj.get('block_handover_s', 1.5))
        self.rejoin_handovers = 0
        self.force_stuck = False
        self.rejoin_events = []
        self.rejoin_target = None
        self.reverse_events = []
        self.detect_first = []
        self.detect_confirm = []
        self.detect_pairs = []
        self.depart_events = []
        self.max_lat_err_seen = 0.0
        mo = o2.get('motion', {})
        self.motion_window = float(mo.get('window_s', 1.0))
        self.motion_eps = float(mo.get('min_move_m', 0.04))
        self.motion_speed_eps = float(mo.get('min_speed_mps', 0.03))
        self.motion_hist = []
        self.moved_window_m = -1.0
        self.tick_prev = None
        self.tick_dt = 0.0
        self.tick_dt_max = 0.0
        self.tick_late = 0
        self.tick_hist = []
        self.rejoin_blocked_since = None
        self.av_ld_min = float(ac.get('lookahead_min_m', self.ld_min))
        self.av_ld_base = float(ac.get('lookahead_base_m', self.ld_base))
        self.av_ld_gain = float(ac.get('lookahead_gain', self.ld_gain))
        self.av_lat_i_gain = float(ac.get('lat_i_gain', self.lat_i_gain))
        self.av_lat_i_clamp = float(ac.get('lat_i_clamp', self.lat_i_clamp))
        self.plan_clear_gap = []
        self.relax_min_obs_clear = {}
        pl = o2.get('plan_age', {})
        self.plan_slow_after = float(pl.get('slow_after_s', 0.6))
        self.plan_stop_after = float(pl.get('stop_after_s', 1.5))
        self.scan_stop_after = float(pl.get('scan_stop_after_s', 1.0))
        self.plan_slow_factor = float(pl.get('slow_factor', 0.4))
        self.plan_stamp = None
        self.plan = None
        self.pose_t = None
        self.planning_input = None
        self.planning_epoch = 0
        self.plan_age_now = 0.0
        self.plan_age_max = 0.0
        self.plan_slowdown = max(1, int(getattr(args, 'plan_slowdown', 1) or 1))
        self.ctl_dt_max = 0.0
        self.ctl_late_count = 0
        self.tf_age_max = 0.0
        self.scan_cb_overruns = 0
        self.rtf = 0.0
        self.rtf_min = 9.9
        self.sim_t = None
        self.sim_wall = None
        self.amcl_ms = 0.0
        self.amcl_ms_max = 0.0
        self.amcl_last_wall = None
        if session.sim:
            self.create_subscription(Clock, '/clock', self.on_clock, SENSOR,
                                     callback_group=self.cb_sensor)
        self.dynguard = ob.DynamicGuard(
            bundle, o2.get('dynamic', {}),
            {'length': self.body_len, 'width': self.body_wid})
        self.dyn_enable = bool(o2.get('dynamic', {}).get('enable', True))
        self.dyn_steer = bool(o2.get('dynamic', {}).get('steer_around', True))
        self.dyn_same_cos = float(o2.get('dynamic', {}).get('same_dir_cos', 0.6))
        self.wall_base = float(o2.get('wall_base_m', 0.12))
        self.wall_cap = float(o2.get('wall_cap_m', 0.60))
        self.yaw_sigma_floor = float(o2.get('yaw_sigma_floor_rad', 0.0175))
        self.yaw_sigma_max = float(o2.get('yaw_sigma_max_rad', 0.0698))
        self.range_cfg = o2.get('range_from_speed', {})
        self.confirm_frames = int(o2.get('confirm_frames', 3))
        self.confirm_window = float(o2.get('confirm_window_s', 0.8))
        self.cluster_link = int(o2.get('cluster_link_cells', 1))
        self.cluster_min = int(o2.get('cluster_min_points', 3))
        self.ghost_events = 0
        self.ghost_avoid_events = 0
        self.align_log = []
        self.last_align = {'dx': 0.0, 'dy': 0.0, 'dyaw': 0.0, 'quality': 0.0}
        self.yaw_sigma = self.yaw_sigma_floor
        self.cur_detect_range = float(self.range_cfg.get('max_m', 4.0))
        self.plan_info = []
        self.dyn = {'action': 'none', 'min_clear': float('inf'), 'speed_cap': None,
                    'track_id': None, 'kind': None}
        self.dyn_stop_since = None
        self.obs_clear_now = float('inf')
        self.wall_clear_now = float('inf')
        self.scan_ms = 0.0
        self.plan_ms = 0.0
        self.scan_ms_max = 0.0
        self.plan_ms_max = 0.0
        self.loop_dt = 0.0
        self.idx_jump = 0
        self.scan_valid_frac = 0.0
        self.scan_below_min = 0
        self.scan_near_m = 0.0
        self.body_wall_clr = 0.0
        self.relax_stage_now = 0
        self.n_tracks = 0
        self.n_static = 0
        self.n_dynamic = 0

        st = o2.get('stuck', {})
        self.stuck_enable = bool(st.get('enable', True))
        self.stuck_eps = float(st.get('progress_eps_m', 0.05))
        self.stuck_trigger = float(st.get('trigger_s', 3.0))
        self.stuck_rev_m = float(st.get('reverse_m', 0.4))
        self.stuck_rev_v = float(st.get('reverse_speed_mps', 0.25))
        self.stuck_rev_k = float(st.get('reverse_kappa', 1.2))
        self.stuck_rear_min = float(st.get('rear_clear_min_m', 0.35))
        self.stuck_max = int(st.get('max_attempts', 3))
        self.reverse_budget_m = float(st.get('reverse_budget_m', 0.6))
        self.reverse_step_cap_m = float(st.get('reverse_step_cap_m', 0.3))
        self.reverse_standstill_s = float(st.get('reverse_standstill_s', 2.5))
        self.reverse_stop_dist_m = float(st.get('reverse_stop_dist_m', 0.10))
        self.escape_probe_m = float(st.get('escape_probe_m', 0.8))
        self.escape_margin_m = float(st.get('escape_margin_m', 0.02))
        self.escape_samples = int(st.get('escape_samples', 9))
        self.reverse_target_m = 0.0
        self.reverse_aborts = 0
        self.no_escape_events = 0
        self.reverse_used_m = 0.0
        self.cycle_count = 0
        self.stuck_hard_limit = float(st.get('hard_stop_limit_s', 4.5))
        self.stuck_state = 'idle'
        self.pose_hist = []
        self.trail = []
        self.trail_step = float(st.get('trail_step_m', 0.05))
        self.trail_max = int(st.get('trail_points', 120))
        self.stuck_attempts = 0
        self.forward_blocked_since = None
        self.stuck_since = None
        self.stuck_from = None
        self.stuck_dir = 1.0
        self.stuck_kappa_cmd = 0.0
        self.stuck_steer_label = 'right'
        self.stuck_yaw_label = 'left'
        self.stuck_events = []
        self.path_progress_m = 0.0
        self.last_prog_idx = None
        self.last_prog_t = None
        self.stop_run_start = None
        self.max_stop_s = 0.0

        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self, spin_thread=False)
        self.cmd_pub = self.create_publisher(Twist, topics.get('cmd_vel', '/cmd_vel'), 10)
        self.path_pub = self.create_publisher(Path, '/race_path', LATCHED)
        self.local_pub = self.create_publisher(Path, '/local_path', 10)
        self.obs_pub = self.create_publisher(Marker, '/obstacles', 10)
        self.create_subscription(LaserScan, topics.get('scan', '/scan'), self.on_scan, SENSOR,
                                 callback_group=self.cb_plan)
        self.create_subscription(Bool, '/race/estop', self.on_estop, 10)
        self.nomotion_client = self.create_client(Empty, '/request_nomotion_update',
                                                  callback_group=self.cb_sensor)
        self.nomotion_future = None
        self.nomotion_last = float('-inf')
        self.odom_topic = bundle['odom_topic']
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, SENSOR,
                                 callback_group=self.cb_sensor)
        self.create_subscription(TFMessage, '/tf', self.on_tf, SENSOR,
                                 callback_group=self.cb_sensor)

        self.status_type = None
        self.status = None
        self.last_status_t = None
        self.vehicle_state = (None,None)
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
        self.last_odom_t = None
        self.v_meas = 0.0
        self.lidar_x = float(cfg.get('body', {}).get('lidar_x_m', 0.124))
        self.lidar_y = 0.0
        self.lidar_from_tf = False
        self.lidar_yaw = 0.0
        self.lidar_frame = None
        self.scan_tf_missing = 0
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
        self.scan_timer = self.create_timer(0.02, self.process_pending_scan,
                                            callback_group=self.cb_plan)
        self.timer = self.create_timer(1.0 / self.rate_hz, self.control_step,
                                       callback_group=self.cb_control)

    def log(self, msg):
        print(msg, flush=True)
        self.events.append({'t': self.run_time(), 'msg': msg})

    def run_time(self):
        return 0.0 if self.start_time is None else time.time() - self.start_time

    def on_clock(self, msg):
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        w = time.time()
        if self.sim_t is None:
            self.sim_t, self.sim_wall = t, w
        elif w > self.sim_wall + 0.5:
            dt_sim = t - self.sim_t
            dt_wall = w - self.sim_wall
            if dt_wall > 0:
                self.rtf = dt_sim / dt_wall
                self.rtf_min = min(self.rtf_min, self.rtf)
            self.sim_t, self.sim_wall = t, w

    def on_odom(self, msg):
        self.odom = msg
        self.odom_count += 1
        self.v_meas = float(msg.twist.twist.linear.x)
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        age=self.get_clock().now().nanoseconds*1e-9-stamp
        if math.isfinite(age) and -.1<=age<=.5:
            self.last_odom_t = time.time()-max(age,0.)

    def on_gt(self, msg):
        p = msg.pose.pose.position
        self.gt = [float(p.x), float(p.y), float(rl.yaw_from_quat(msg.pose.pose.orientation))]
        self.gt_count += 1

    def on_status(self, msg):
        self.status = msg
        self.status_count += 1
        self.last_status_t = time.time()
        self.vehicle_state = (msg,self.last_status_t)

    def set_estop(self, engaged=None, source='keyboard'):
        with self.out_lock:
            want = not self.estop if engaged is None else bool(engaged)
            if want == self.estop:
                return
            # Disarm before releasing estop; no publish can interleave.
            self.started = False
            self.estop = want
            self.kappa_prev = 0.
            self.lat_i = 0.
            self.last_ctl = None
            out = Twist()
            self.cmd_pub.publish(out)
            self.last_cmd = (0.0, 0.0)
            # Publish zero before waiting on any plan lock. Keep output locked
            # until invalidation finishes, so release+go cannot reuse old work.
            RaceNodeReal.invalidate_plan(self)
        self.log('estop %s from %s; type go after release to restart'
                 % ('ENGAGED' if want else 'released', source))

    def on_estop(self, msg):
        self.set_estop(msg.data, '/race/estop')

    def invalidate_plan(self):
        # Only a stop transition advances the epoch. Ordinary control ticks
        # must not invalidate an otherwise healthy in-flight planner result.
        with self.plan_lock:
            self.planning_epoch += 1
            self.planning_input = None
            self.plan = None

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
            if key == ('odom', 'base_link'):
                p,q=tr.transform.translation,tr.transform.rotation
                age=self.get_clock().now().nanoseconds*1e-9-stamp
                if (all(math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w,stamp,age))
                        and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)<=.1
                        and age>=-.1):
                    prior=self.raw_odom_pose
                    if prior is None or stamp>=prior[4]:
                        self.raw_odom_pose=(float(p.x),float(p.y),
                            yaw_from_quat(q.x,q.y,q.z,q.w),time.time()-max(0.,age),stamp)

    def map_pose(self):
        try:
            tr = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None, None
        t = tr.transform.translation
        pose = [float(t.x), float(t.y), float(rl.yaw_from_quat(tr.transform.rotation))]
        stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        if not all(math.isfinite(v) for v in (*pose,stamp,now)):
            return None, None
        if now-stamp < -.1:
            return None,None
        return pose, max(0.0, now - stamp)

    def laser_pose_at(self, stamp):
        try:
            tr = self.buf.lookup_transform('map', 'base_link', stamp)
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None
        q = tr.transform.rotation
        bx = float(tr.transform.translation.x)
        by = float(tr.transform.translation.y)
        byaw = yaw_from_quat(float(q.x), float(q.y), float(q.z), float(q.w))
        c, sn = math.cos(byaw), math.sin(byaw)
        return (bx + c * self.lidar_x - sn * self.lidar_y,
                by + sn * self.lidar_x + c * self.lidar_y,
                byaw + self.lidar_yaw)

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
        q = tr.transform.rotation
        self.lidar_yaw = yaw_from_quat(float(q.x), float(q.y), float(q.z), float(q.w))
        self.lidar_frame = frame
        self.lidar_from_tf = True
        self.log('lidar frame "%s" at base_link + (%.4f, %.4f) m, yaw %+.4f rad '
                 'from /tf_static'
                 % (frame, self.lidar_x, self.lidar_y, self.lidar_yaw))

    def on_scan(self, msg):
        received = time.time()
        self.scan = msg
        self.scan_count += 1
        if self.scan_t0 is None:
            self.scan_t0 = received
        if not self.lidar_from_tf:
            self.resolve_lidar()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if not math.isfinite(age) or age < -0.1 or age > self.scan_stop_after:
            return
        scan_t = received - max(age, 0.0)
        if self.last_scan_t is not None and scan_t <= self.last_scan_t:
            return
        self.scan_usable=scan_is_usable(msg)
        if not self.scan_usable:
            return
        self.last_scan_t = scan_t
        raw_pending=getattr(self,'raw_scan_pending',None)
        if raw_pending is not None:
            raw_pending.append((msg,scan_t,received))
        if not self.initialized or not self.started or self.estop:
            self.pending_scans.clear()
            return
        if self.avoid_enable:
            self.pending_scans.append((msg, scan_t, received))

    def process_pending_scan(self):
        RaceNodeReal.process_pending_raw_scan(self)
        if not self.started or self.estop or self.halted or self.finished:
            self.pending_scans.clear()
            return
        while self.pending_scans:
            msg, scan_t, received = self.pending_scans[0]
            if time.time() - scan_t > self.scan_stop_after:
                self.pending_scans.popleft()
                continue
            lp = self.laser_pose_at(rclpy.time.Time.from_msg(msg.header.stamp))
            if lp is None:
                if time.time() - received < self.scan_tf_wait_s:
                    return
                self.scan_tf_missing += 1
                self.pending_scans.popleft()
                continue
            self.pending_scans.popleft()
            try:
                self.process_scan(msg, scan_t, lp)
            except Exception as exc:
                self.exit_reason = 'planner error: %s: %s' % (type(exc).__name__,exc)
                self.finished = True
                self.request_stop(self.exit_reason)
                traceback.print_exc()
            return

    def cache_raw_scan(self, msg, scan_t):
        if not self.lidar_from_tf or msg.header.frame_id!=self.lidar_frame:
            return False
        try:
            tr=self.buf.lookup_transform('odom','base_link',
                                         rclpy.time.Time.from_msg(msg.header.stamp))
        except (LookupException,ConnectivityException,ExtrapolationException):
            return False
        p,q=tr.transform.translation,tr.transform.rotation
        if (not all(math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w))
                or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>.1):
            return False
        yaw=yaw_from_quat(q.x,q.y,q.z,q.w);c,s=math.cos(yaw),math.sin(yaw)
        points=[]
        for i,r in enumerate(msg.ranges):
            if not math.isfinite(r) or not msg.range_min<r<=msg.range_max:
                continue
            a=msg.angle_min+i*msg.angle_increment+self.lidar_yaw
            x=self.lidar_x+r*math.cos(a);y=self.lidar_y+r*math.sin(a)
            points.append((float(p.x+c*x-s*y),float(p.y+s*x+c*y)))
        self.raw_scan_snapshot=(tuple(points),scan_t,msg.header.frame_id)
        return True

    def process_pending_raw_scan(self):
        pending=getattr(self,'raw_scan_pending',None)
        while pending:
            msg,scan_t,received=pending[0]
            if time.time()-scan_t>self.scan_stop_after:
                pending.popleft();continue
            if not RaceNodeReal.cache_raw_scan(self,msg,scan_t):
                if time.time()-received<self.scan_tf_wait_s:
                    break
                pending.popleft();continue
            pending.popleft()
        for prefix in ('raw','control'):
            debug=getattr(self,prefix+'_debug_queue',None)
            if debug is None:continue
            try:data=debug.get_nowait()
            except queue.Empty:continue
            try:
                index=data.pop('index')
                snap=data.pop('snapshot',None)
                if snap is not None:
                    data.update(offset=snap.offset,cap=snap.cap,obs_pts=snap.obs_pts,
                        dynamic_objects=np.asarray(snap.dynamic_obstacles).reshape(-1,5),
                        info=json.dumps(snap.info),dyn=json.dumps(snap.dyn),scan_t=snap.scan_t,
                        path_xy=self.path_xy,path_normals=self.path_normals,
                        path_heading=self.path_heading,path_ds=np.diff(np.r_[self.path_s,self.path_len]),
                        path_kappa=self.planner.kappa,left_b=self.left_b,right_b=self.right_b,
                        field_free=self.field.free,resolution=self.field.resolution,
                        origin=self.field.origin,cfg=json.dumps(self.cfg))
                filename=self.session.path('%s_debug_%02d.npz'%(prefix,index))
                temporary=filename+'.tmp.npz'
                np.savez_compressed(temporary,**data)
                os.replace(temporary,filename)
            except (OSError,ValueError) as exc:
                self.log('%s debug export failed: %s'%(prefix,exc))
    def process_scan(self, msg, scan_t, lp):
        _t_scan0 = time.time()
        # Read the whole control state once. NumPy releases the GIL during
        # clustering; later independent reads could otherwise mix control ticks.
        state = self.planning_input
        if state is None:
            return
        pose,pose_t,_plan_idx,measured_v,_plan_kappa,_plan_lat_i,epoch = state
        if not math.isfinite(measured_v):
            return
        now = time.time()

        cov = self.localization_cov()
        yaw_sigma = self.yaw_sigma_floor
        if cov is not None and cov[2] == cov[2]:
            yaw_sigma = max(yaw_sigma, math.sqrt(max(cov[2], 0.0)))
        self.cur_detect_range = ob.detect_range(abs(self.v_meas), self.range_cfg,
                                                self.speed_max)

        r = np.asarray(msg.ranges, dtype=np.float64)
        ang = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        limit = min(msg.range_max, self.cur_detect_range)
        ok = np.isfinite(r) & (r > msg.range_min) & (r < limit)
        fin = np.isfinite(r)
        valid_all = fin & (r > msg.range_min) & (r < msg.range_max)
        self.scan_valid_frac = float(valid_all.mean()) if len(r) else 0.0
        self.scan_below_min = int((fin & (r <= msg.range_min)).sum())
        self.scan_near_m = float(r[valid_all].min()) if bool(valid_all.any()) else 0.0
        clusters = []
        if np.any(ok):
            lx, ly, lyaw = lp
            a = lyaw + ang[ok]
            rr = r[ok]
            pts = np.stack([lx + rr * np.cos(a), ly + rr * np.sin(a)], axis=1)
            dx, dy, dyaw, q = self.aligner.align(pts, (lx, ly))
            self.last_align = dict(self.aligner.last)
            if self.aligner.last.get('applied'):
                pts = ob.apply_correction(pts, dx, dy, dyaw, lx, ly)
                yaw_sigma = max(self.yaw_sigma_floor,
                                yaw_sigma * (1.0 - min(q, 0.9)))
            yaw_sigma = min(yaw_sigma, self.yaw_sigma_max)
            thr = ob.wall_threshold(rr, self.wall_base, yaw_sigma, cap_m=self.wall_cap)
            clr = self.field.clearance(pts[:, 0], pts[:, 1])
            sel = clr > thr
            cand = pts[sel]
            if len(cand):
                clusters = ob.cluster_points(cand, self.obs_cell, self.cluster_link,
                                             self.cluster_min)
        self.yaw_sigma = yaw_sigma
        if len(self.align_log) < 20000:
            self.align_log.append({'t': self.run_time(), 'dx': self.last_align.get('dx', 0.0),
                                   'dy': self.last_align.get('dy', 0.0),
                                   'dyaw': self.last_align.get('dyaw', 0.0),
                                   'q': self.last_align.get('quality', 0.0),
                                   'applied': bool(self.last_align.get('applied')),
                                   'yaw_sigma': yaw_sigma,
                                   'points': self.last_align.get('points', 0)})

        self.tracker.step(clusters, scan_t)
        self.tracker.clear_visible_free(
            lp, ang, r, msg.range_min, msg.range_max, scan_t,
            padding=0.2 + self.cur_detect_range * math.tan(min(yaw_sigma, self.yaw_sigma_max)))
        tracks = self.tracker.tracks
        if pose is not None:
            for tr in tracks:
                pp = tr.pos()
                rng = float(math.hypot(pp[0] - pose[0], pp[1] - pose[1]))
                if getattr(tr, 'r_first', None) is None:
                    tr.r_first = rng
                    self.detect_first.append(rng)
                if tr.confirmed and getattr(tr, 'r_confirm', None) is None:
                    tr.r_confirm = rng
                    self.detect_confirm.append(rng)
                    self.detect_pairs.append((tr.r_first, rng, float(self.v_meas)))
        confirmed = [t for t in tracks if t.confirmed]
        statics = [t for t in confirmed if t.static]
        dynamics = [t for t in confirmed if not t.static]
        motion_tracks = [t for t in confirmed if not t.static or t.motion_hint]
        self.n_tracks = len(tracks)
        self.n_static = len(statics)
        self.n_dynamic = len(dynamics)

        obs_pts = []
        for t in statics:
            obs_pts.append(ob.box_outline(t.x[0], t.x[1],
                                          max(t.size[0], self.obs_cell),
                                          max(t.size[1], self.obs_cell), n=6))
        obs = np.vstack(obs_pts) if obs_pts else np.zeros((0, 2))
        self.obs_count = len(statics)

        if len(statics) and now - self.last_obs_log > 2.0:
            self.last_obs_log = now
            dd = [math.hypot(t.x[0] - pose[0], t.x[1] - pose[1]) for t in statics]
            self.log('static tracks %d (nearest %.2f m), dynamic %d, align q %.2f'
                     % (len(statics), min(dd), len(dynamics),
                        self.last_align.get('quality', 0.0)))

        n_ahead = int(round(self.cur_detect_range / self.planner.mean_ds)) + \
            int(round(self.planner.ramp_in_m / self.planner.mean_ds))
        dyn_pts = []
        if self.dyn_enable and self.dyn_steer:
            heading_vec = np.array([math.cos(pose[2]), math.sin(pose[2])])
            for t in dynamics:
                v = t.vel()
                sp = float(np.hypot(v[0], v[1]))
                if sp > 1e-3 and float(np.dot(v / sp, heading_vec)) >= self.dyn_same_cos:
                    continue
                for tt in (0.0,):
                    p = t.predict_at(tt)
                    dyn_pts.append(ob.box_outline(p[0], p[1],
                                                  max(t.size[0], self.obs_cell),
                                                  max(t.size[1], self.obs_cell), n=5))
        plan_obs = np.vstack([obs] + dyn_pts) if dyn_pts else obs
        _plan_v = max(abs(measured_v), 0.2)
        _prev_offset = self.offset_full
        _prev_cap = self.speed_cap_full
        _t_plan0 = time.time()
        idxs, off, cap, info = self.planner.plan(
            _plan_idx, n_ahead, 5, plan_obs, _prev_offset, self.speed_max,
            pose=pose, v=_plan_v, kappa0=_plan_kappa, prev_cap=_prev_cap,
            static_obs=obs, obstacle_age=max(0.,time.time()-scan_t),
            dynamic_obstacles=[t.motion_state() for t in motion_tracks],
            initial_lat_i=_plan_lat_i)
        self.plan_ms = 1000.0 * (time.time() - _t_plan0)
        self.plan_ms_max = max(self.plan_ms_max, self.plan_ms)
        if getattr(self.args, 'debug_plans', False) and any(not i['feasible'] for i in info):
            count = getattr(self, '_debug_count', 0)
            if count < 8 and time.time() - getattr(self, '_debug_last', 0.0) > 2.0:
                self._debug_count = count + 1
                self._debug_last = time.time()
                np.savez_compressed(
                    self.session.path('plan_debug_%02d.npz' % count),
                    path_xy=self.path_xy, path_normals=self.path_normals,
                    path_heading=self.path_heading, path_ds=np.diff(np.r_[self.path_s, self.path_len]),
                    path_kappa=self.planner.kappa, left_b=self.left_b, right_b=self.right_b,
                    field_free=self.field.free, resolution=self.field.resolution,
                    origin=self.field.origin, pose=pose, start_idx=_plan_idx,
                    n_ahead=n_ahead, v=_plan_v, kappa0=_plan_kappa, initial_lat_i=_plan_lat_i,
                    prev_offset=_prev_offset, prev_cap=_prev_cap, speed_max=self.speed_max,
                    obs=obs, plan_obs=plan_obs, tracks=json.dumps([t.as_dict() for t in tracks]),
                    info=json.dumps(info), cfg=json.dumps(self.cfg))
        if self.plan_slowdown > 1:
            time.sleep(0.001 * self.plan_ms * (self.plan_slowdown - 1))
            self.plan_ms *= self.plan_slowdown
            self.plan_ms_max = max(self.plan_ms_max, self.plan_ms)
        if len(cap)>5 and cap[5]<=1e-6 and any(not i['feasible'] for i in info):
            # A stop updates perception/caps, not the committed steering path.
            # That path may resume only after a fresh rollout validates it.
            off = np.asarray(_prev_offset)[idxs].copy()
            for item in info:
                item['executed_offset_source'] = 'retained_while_stopped'
        new_off = np.zeros(self.n_path)
        new_off[idxs] = off
        new_cap = np.full(self.n_path, self.speed_max)
        new_cap[idxs] = np.minimum(cap, self.speed_max)
        self.plan_info = info
        self.obs_clear_now = min([i['obs_clear'] for i in info], default=float('inf'))
        self.relax_stage_now = max([int(i.get('relax_stage', 0)) for i in info], default=0)
        for i in info:
            if i.get('rollout') and 'plan_obs_clear' in i:
                self.plan_clear_gap.append(i['plan_obs_clear'] - i['obs_clear'])
            st = int(i.get('relax_stage', 0))
            if st > 0:
                cur = self.relax_min_obs_clear.get('stage%d' % st)
                v = float(i['obs_clear'])
                if cur is None or v < cur:
                    self.relax_min_obs_clear['stage%d' % st] = v
        self.wall_clear_now = min([i['wall_clear'] for i in info], default=float('inf'))
        active = bool(np.any(np.abs(off) > 0.02))
        if active and not self.avoiding:
            for i in info:
                self.log('obstacle idx %d-%d: pass %s offset %+.2f m, obstacle clearance '
                         '%.3f m (plan %.3f m), wall clearance %.3f m, feasible=%s%s%s, '
                         'speed cap %.2f'
                         % (i['idx_a'], i['idx_b'], i['side'], i['offset'],
                            i['obs_clear'], i.get('plan_obs_clear', i['obs_clear']),
                            i['wall_clear'], i['feasible'],
                            ' (side held)' if i.get('held') else '',
                            ' [rollout]' if i.get('rollout') else '', i['speed_cap']))
                if i.get('relax_stage', 0) > 0:
                    self.log('  margins relaxed to stage %d: obstacle %.3f m, wall %.3f m'
                             % (i['relax_stage'], i['need_obs'], i['need_wall']))
            if not statics:
                self.ghost_avoid_events += 1
        if not active and self.avoiding:
            self.log('obstacle passed, back to the global path')
        self.avoiding = active

        if self.dyn_enable and motion_tracks:
            def ego_factory(speed):
                return [self.checker.rollout_fast(pose, speed, _plan_kappa, new_off,
                                            horizon=self.dynguard.horizon_s, start_idx=_plan_idx,
                                            initial_lat_i=_plan_lat_i),
                        self.checker.rollout_fast(pose, abs(measured_v), _plan_kappa, new_off,
                                            horizon=self.dynguard.horizon_s, start_idx=_plan_idx,
                                            v_target=speed, accel=float(self.cfg['limits']['a_long_max']),
                                            initial_lat_i=_plan_lat_i)]
            plan_limit=float(new_cap[_plan_idx])
            intended=min(float(self.path_speed[_plan_idx]),self.speed_max,plan_limit)
            intended=min(max(intended,self.v_min)*self.v_gain,self.speed_max,plan_limit)
            new_dyn = self.dynguard.assess_motion(
                ego_factory,max(0.,intended),
                confirmed,age=max(0.,time.time()-scan_t))
            self.dyn = new_dyn
            if self.dyn['conflict'] and now - getattr(self, '_dyn_log', 0.0) > 1.0:
                self._dyn_log = now
                self.log('dynamic track %s (%s): clearance %.3f m at t+%.2f s -> %s'
                         % (self.dyn['track_id'], self.dyn['kind'], self.dyn['min_clear'],
                            self.dyn['min_t'] or 0.0, self.dyn['action']))
        else:
            new_dyn = {'action': 'none', 'min_clear': float('inf'), 'speed_cap': None,
                       'track_id': None, 'kind': None, 'conflict': False,
                       'follow': False}
            self.dyn = new_dyn
        snap = build_snapshot(self.n_path, idxs, off, cap, self.speed_max, new_dyn,
                              scan_t=scan_t, pose_t=pose_t, done_t=time.time(),
                              info=info, obs_pts=obs,
                              dynamic_obstacles=[t.motion_state() for t in motion_tracks])
        with self.plan_lock:
            if epoch != self.planning_epoch:
                return
            self.plan = snap
            self.offset_full = snap.offset
            self.speed_cap_full = snap.cap
        self.publish_local(idxs, off, obs)
        self.scan_ms = 1000.0 * (time.time() - _t_scan0)
        self.scan_ms_max = max(self.scan_ms_max, self.scan_ms)
        if self.scan_ms > 1000.0 / max(self.scan_hz(), 1.0):
            self.scan_cb_overruns += 1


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

    def publish_cmd(self, v, kappa, force=False):
        with self.out_lock:
            if not force and (self.halted or self.finished or self.estop
                              or not self.started):
                v, kappa = 0.0, 0.0
            omega = kappa * v
            v, omega, ok = finite_cmd(v, omega)
            if not ok:
                self.nonfinite_blocked += 1
                self.state = 'nonfinite'
                if time.time() - getattr(self, '_nf_log', 0.0) > 1.0:
                    self._nf_log = time.time()
                    self.log('non-finite command blocked, publishing zero')
            out = Twist()
            out.linear.x = v
            out.angular.z = omega
            self.cmd_pub.publish(out)
            self.last_cmd = (v, omega)
            return v

    def request_stop(self, reason):
        with self.out_lock:
            self.halted = True
        self.halt()
        self.log('stop requested: %s' % reason)

    def halt(self, n=1):
        for _ in range(n):
            with self.out_lock:
                out = Twist()
                self.cmd_pub.publish(out)
                self.last_cmd = (0.0, 0.0)

    def raw_scan_guard(self, speed, kappa):
        """Read coherent producer snapshots; no TF query or NumPy on control."""
        deadline=time.monotonic()+.008
        self.raw_guard_context=None
        snapshot=self.raw_scan_snapshot
        current=self.raw_odom_pose
        if self.scan_usable is False:
            return False,'raw_scan_invalid'
        if snapshot is None:
            return False,'raw_scan_pending'
        if current is None:
            return False,'raw_odom_tf_missing'
        now=time.time();raw_age=now-snapshot[1];tf_age=now-current[3]
        if not math.isfinite(raw_age) or raw_age<-.1 or raw_age>self.scan_stop_after:
            return False,'raw_scan_stale'
        if not math.isfinite(tf_age) or tf_age<-.1 or tf_age>self.tf_stop:
            return False,'raw_scan_tf_stale'
        if self.scan is not None and self.scan.header.frame_id!=snapshot[2]:
            return False,'raw_scan_mount_missing'
        cx,cy,cyaw=current[:3];c,s=math.cos(cyaw),math.sin(cyaw)
        points=[]
        for j,(x,y) in enumerate(snapshot[0]):
            if j%64==0 and time.monotonic()>=deadline:
                return False,'raw_guard_timeout'
            dx,dy=x-cx,y-cy
            points.append((c*dx+s*dy,-s*dx+c*dy))
        odom=self.odom
        measured=float(odom.twist.twist.linear.x)
        yaw_rate=float(odom.twist.twist.angular.z)
        if not all(math.isfinite(v) for v in (measured,yaw_rate)):
            return False,'raw_odom_invalid'
        actual_kappa=yaw_rate/measured if abs(measured)>1e-3 else 0.
        curvatures=tuple(dict.fromkeys((0.,float(kappa),actual_kappa)))
        decel=float(self.cfg.get('limits',{}).get('a_long_max',.6))
        margin=float(self.cfg.get('race',{}).get('obs2',{}).get('plan',{}).get(
            'obs_clear_floor_m',.06))
        reaction=.15+max(0.,raw_age,tf_age)
        if getattr(getattr(self,'args',None),'debug_plans',False):
            self.raw_guard_context=dict(points=tuple(points),speed=speed,
                measured_speed=measured,kappa=kappa,actual_kappa=actual_kappa,
                body_length=self.body_len,body_width=self.body_wid,decel=decel,
                margin=margin,reaction_s=reaction,scan_age=raw_age,tf_age=tf_age,
                wall_time=now,pose_odom=current[:3])
        safe=all(ob.braking_sweep_is_safe(points,max(abs(measured),speed),curvature,
            self.body_len,self.body_wid,decel,reaction_s=reaction,margin=margin,
            deadline=deadline) for curvature in curvatures)
        return safe,('' if safe else 'raw_guard_timeout' if time.monotonic()>=deadline
                     else 'raw_obstacle')

    def queue_raw_debug(self, reason):
        data=getattr(self,'raw_guard_context',None)
        if data is None or not getattr(self.args,'debug_plans',False):
            return
        now=time.monotonic();count=getattr(self,'_raw_debug_count',0)
        if now-getattr(self,'_raw_debug_last',float('-inf'))<2.:
            return
        data=dict(data,index=count%16,sequence=count,reason=reason,wall_time=time.time())
        try:self.raw_debug_queue.put_nowait(data)
        except queue.Full:return
        self._raw_debug_count=count+1;self._raw_debug_last=now

    def queue_control_debug(self, snapshot, pose, idx, kappa_start, lat_i_start,
                            target, heading_error):
        if snapshot is None or not getattr(self.args,'debug_plans',False):return
        now=time.monotonic();count=getattr(self,'_control_debug_count',0)
        if now-getattr(self,'_control_debug_last',float('-inf'))<2.:return
        data=dict(index=count%16,sequence=count,snapshot=snapshot,pose=tuple(pose),start_idx=idx,
            v=float(self.v_meas),kappa0=kappa_start,initial_lat_i=lat_i_start,
            target=tuple(target),heading_error=heading_error,wall_time=time.time(),
            dynamic_age=self.recovery_dynamic_age,body_length=self.body_len,
            body_width=self.body_wid,rejoin_state=self.rejoin_state,
            stop_reasons=json.dumps(self.stop_reasons),
            command_candidates=json.dumps(getattr(self,'last_command_candidates',[])))
        try:self.control_debug_queue.put_nowait(data)
        except queue.Full:return
        self._control_debug_count=count+1;self._control_debug_last=now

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
        elif not scan_is_usable(self.scan):
            fails.append('malformed or unusable /scan data')
        elif hz < want_hz:
            fails.append('/scan at %.1f Hz, under the %.1f Hz minimum' % (hz, want_hz))
        else:
            notes.append('/scan %.1f Hz, %d beams, %.1f deg span'
                         % (hz, len(self.scan.ranges),
                            math.degrees(self.scan.angle_max - self.scan.angle_min)))
        if not self.lidar_from_tf:
            (notes if self.session.sim else fails).append(
                'lidar mount not found in TF (config fallback x=%.3f m)' % self.lidar_x)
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
            if not all(math.isfinite(v) for v in cov):
                fails.append('nonfinite localization covariance')
            elif cov[0] > cxy or cov[1] > cxy:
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
        w = time.time()
        if self.amcl_last_wall is not None:
            self.amcl_ms = 1000.0 * (w - self.amcl_last_wall)
            self.amcl_ms_max = max(self.amcl_ms_max, self.amcl_ms)
        self.amcl_last_wall = w

    def refresh_localization_while_stopped(self, now):
        # AMCL's motion threshold can otherwise make a covariance stop permanent:
        # no movement -> no measurement update -> covariance never recovers.
        # Request a stationary scan update asynchronously, keeping output at zero.
        if now-self.nomotion_last < 1. or not self.nomotion_client.service_is_ready():
            return
        if self.nomotion_future is not None and not self.nomotion_future.done():
            return
        self.nomotion_last=now
        self.nomotion_future=self.nomotion_client.call_async(Empty.Request())

    def find_nearest(self, pose, globally=False):
        if globally:
            d = np.hypot(self.path_xy[:, 0] - pose[0], self.path_xy[:, 1] - pose[1])
            return int(np.argmin(d))
        lo = self.nearest_idx - self.proj_back
        idxs = (np.arange(lo, lo + self.proj_back + self.proj_fwd) % self.n_path)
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
                with self.out_lock:
                    can_start = not (self.started or self.estop or self.halted)
                    if can_start:
                        self.started = True
                if can_start:
                    self.log('GO')
            elif line in ('e', 'estop', 'stop'):
                self.set_estop(source='keyboard')
            elif line in ('q', 'quit'):
                self.exit_reason = 'operator quit'
                self.finished = True

    def control_step(self):
        _tick = time.time()
        self.last_command_candidates=[]
        if self.tick_prev is not None:
            self.tick_dt = _tick - self.tick_prev
            self.tick_dt_max = max(self.tick_dt_max, self.tick_dt)
            if self.tick_dt > 2.0 / max(self.rate_hz, 1.0):
                self.tick_late += 1
            self.tick_hist.append(self.tick_dt)
            if len(self.tick_hist) > 20000:
                self.tick_hist.pop(0)
        self.tick_prev = _tick
        self.handle_keys()
        if self.finished:
            self.halt()
            return
        pose, age = self.map_pose()
        self.pose = pose
        now = time.time()
        self.pose_t = None if age is None else (now - age)
        if age is not None:
            self.tf_age_max = max(self.tf_age_max, age)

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
            if not getattr(self,'_tf_hold',False):
                RaceNodeReal.invalidate_plan(self)
            self._tf_hold=True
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
        self._tf_hold=False

        candidate_idx=self.find_nearest(pose)
        quality = ([] if self.session.sim else vehicle_status_issues(
            *self.vehicle_state,now,self.cfg))
        if self.scan_usable is False:
            quality.append('scan_invalid')
        cov = self.localization_cov()
        if cov is not None and (not all(math.isfinite(v) for v in cov)
                or cov[0] > float(self.sck.get('cov_xy_max', .25))
                or cov[1] > float(self.sck.get('cov_xy_max', .25))
                or cov[2] > float(self.sck.get('cov_yaw_max', .20))):
            quality.append('localization_untrusted')
        if self.last_odom_t is None or now-self.last_odom_t > .5:
            quality.append('odom_stale')
        if not math.isfinite(self.v_meas):
            quality.append('odom_nonfinite')
        if quality:
            if getattr(self,'_last_quality_stop',None) is None:
                RaceNodeReal.invalidate_plan(self)
            if quality != getattr(self, '_last_quality_stop', None):
                self.log('holding, input quality: %s; covariance=%r, odom_age=%r'
                         % (','.join(quality),cov,None if self.last_odom_t is None
                            else now-self.last_odom_t))
            self._last_quality_stop=quality
            self.state = 'input_lost'
            self.stop_reasons = quality
            self.halt()
            if 'localization_untrusted' in quality:
                self.refresh_localization_while_stopped(now)
            self.lat_i = 0.
            self.kappa_prev = 0.
            self.record(pose,age,0.,0.,0.,0.)
            self.check_stall(now,0.)
            return
        self._last_quality_stop=None
        with self.plan_lock:
            if self.started and not self.estop and not self.halted:
                self.planning_input=(tuple(pose),self.pose_t,candidate_idx,float(self.v_meas),
                                     float(self.kappa_prev),float(self.lat_i),self.planning_epoch)

        idx = candidate_idx
        d = (idx - self.nearest_idx) % self.n_path
        if d > self.n_path // 2:
            d -= self.n_path
        self.idx_jump = int(d)
        self.loop_dt = 0.0 if self.last_ctl is None else (now - self.last_ctl)
        if self.loop_dt > 0:
            self.ctl_dt_max = max(self.ctl_dt_max, self.loop_dt)
            if self.loop_dt > 2.0 / max(self.rate_hz, 1.0):
                self.ctl_late_count += 1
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

        if not self.trail or math.hypot(pose[0] - self.trail[-1][0],
                                        pose[1] - self.trail[-1][1]) >= self.trail_step:
            self.trail.append((pose[0], pose[1]))
            if len(self.trail) > self.trail_max:
                self.trail.pop(0)
        if self.last_prog_idx is not None:
            step = (idx - self.last_prog_idx) % self.n_path
            if step > self.n_path // 2:
                step -= self.n_path
            self.path_progress_m += step * self.planner.mean_ds
        self.last_prog_idx = idx

        with self.plan_lock:
            snap = self.plan
        kappa_at_tick_start=float(self.kappa_prev)
        lat_i_at_tick_start=float(self.lat_i)
        self.rejoin_obs_pts = np.empty((0, 2)) if snap is None else snap.obs_pts
        self.rejoin_snap_off = None if snap is None else snap.offset
        self.rejoin_avoiding = bool(snap is not None and
            (snap.avoiding or snap.dyn.get('action','none')!='none'))
        self.recovery_dynamic = () if snap is None else snap.dynamic_obstacles
        self.recovery_dynamic_age = (0. if snap is None or snap.scan_t is None
                                     else max(0., now - snap.scan_t))
        self.plan_age_now = plan_age_of(snap, now)
        scan_age = None if self.last_scan_t is None else now - self.last_scan_t
        if self.stuck_tick(now, pose, snap, scan_age):
            self.lat_i = 0.0
            self.record(pose, age, 0.0, 0.0, self.kappa_prev, self.stuck_v_cmd)
            self.check_stall(now, self.stuck_v_cmd)
            return

        nrm = self.path_normals[idx]
        lat_err = float((pose[0] - self.path_xy[idx, 0]) * nrm[0] +
                        (pose[1] - self.path_xy[idx, 1]) * nrm[1])
        head_err = rl.wrap(pose[2] - float(self.path_heading[idx]))
        try:
            _fp = ob.footprint(pose[0], pose[1], pose[2], self.body_len, self.body_wid,
                               n_side=3)
            self.body_wall_clr = float(self.field.clearance_pts(_fp).min())
        except Exception:
            self.body_wall_clr = -1.0
        try:
            self.body_obs_clr = ob.solid_body_obstacle_distance(
                pose, self.body_len, self.body_wid, self.rejoin_obs_pts)
        except Exception:
            self.body_obs_clr = -1.0
        tracking_err = lat_err - (0.0 if snap is None else float(snap.offset[idx]))
        nominal_blocked = bool(
            snap is not None and float(snap.cap[idx]) <= 1e-6
            and any(not item.get('feasible', False) for item in snap.info)
            and self.plan_age_now is not None and self.plan_age_now <= self.plan_stop_after
            and scan_age is not None and scan_age <= self.scan_stop_after
            and age <= self.tf_stop)
        # The tangent of the offset route includes its entry/exit ramps.
        behind, ahead = (idx - 1) % self.n_path, (idx + 1) % self.n_path
        tangent = self.path_xy[ahead] - self.path_xy[behind]
        if snap is not None:
            tangent = tangent + self.path_normals[ahead] * snap.offset[ahead] \
                              - self.path_normals[behind] * snap.offset[behind]
        route_heading = math.atan2(float(tangent[1]), float(tangent[0]))
        rejoin_heading_error = (rl.wrap(pose[2] - route_heading)
                                 if math.hypot(*tangent) > 1e-6 else float('inf'))
        rejoin = self.rejoin_tick(now, pose, tracking_err, nominal_blocked,
                                  rejoin_heading_error)
        self.rejoin_rejects_total += self.rejoin_rejects
        self.lat_abs.append(abs(lat_err))
        self.lap_lat_abs.append(abs(lat_err))

        dt = min(.2,max(1e-3,self.tick_dt if self.tick_dt > 0. else 1.0/self.rate_hz))
        self.last_ctl = now

        snap_off = self.offset_full if snap is None else snap.offset
        snap_cap = self.speed_cap_full if snap is None else snap.cap
        dyn = self.dyn if snap is None else snap.dyn
        rejoining = self.rejoin_state != 'off'
        profile_rejoin=bool(rejoining and rejoin and rejoin.get('profile'))
        avoid_now = bool(snap is not None and snap.avoiding) or dyn.get('action', 'none') != 'none'
        ld_base = self.av_ld_base if avoid_now else self.ld_base
        ld_gain = self.av_ld_gain if avoid_now else self.ld_gain
        ld_min = self.av_ld_min if avoid_now else self.ld_min
        v_ref = max(float(self.path_speed[idx]), self.v_min)
        if avoid_now:
            v_ref = min(v_ref, float(snap_cap[idx]))
        dyn_cap_pre = dyn.get('speed_cap')
        if dyn_cap_pre is not None:
            v_ref = min(v_ref, max(float(dyn_cap_pre), self.v_min))
        v_ref = max(min(v_ref, self.speed_max), max(abs(self.v_meas), self.v_min))
        def pursuit_at_speed(reference):
            reference=max(float(reference),abs(self.v_meas),self.v_min)
            ld=max(ld_min,ld_base+ld_gain*reference)
            if rejoining and not profile_rejoin:
                ld=self.rejoin_ld
            if self.ld_floor_enable:
                ld=max(ld,self.ld_floor)
            target_idx=self.target_index(idx,ld)
            if rejoining and not profile_rejoin and rejoin and rejoin.get('reachable'):
                target_idx=int(rejoin['idx'])
            offset=float(snap_off[target_idx])
            x=float(self.path_xy[target_idx,0]+self.path_normals[target_idx,0]*offset)
            y=float(self.path_xy[target_idx,1]+self.path_normals[target_idx,1]*offset)
            if self.field.clearance_at(x,y)<.5*self.body_half:
                if profile_rejoin:
                    # The profile proof follows these offset points. A fallback
                    # to a different global target would invalidate that proof.
                    return None
                x,y=map(float,self.path_xy[target_idx])
                if now-getattr(self,'_tgt_log',0.)>1.:
                    self._tgt_log=now
                    self.log('lookahead target at idx %d sits in a wall cell, falling back to '
                             'the global path point' % target_idx)
            dx,dy=x-pose[0],y-pose[1]
            ly=-math.sin(pose[2])*dx+math.cos(pose[2])*dy
            d2=dx*dx+dy*dy
            pp=0. if d2<1e-6 else 2.*ly/d2
            return reference,ld,target_idx,x,y,pp
        initial_pursuit=pursuit_at_speed(v_ref)
        if initial_pursuit is None:
            # Only the final speed-specific target can authorize profile motion.
            initial_pursuit=(v_ref,self.rejoin_ld,idx,float(pose[0]),float(pose[1]),0.)
        v_ref,lookahead,tgt,tx,ty,kappa_pp=initial_pursuit
        self.lookahead_now=lookahead

        dyn_action = dyn.get('action', 'none')
        if dyn_action == 'stop':
            if self.dyn_stop_since is None:
                self.dyn_stop_since = now
            dyn_held = now - self.dyn_stop_since
        else:
            self.dyn_stop_since = None
            dyn_held = 0.0
        self.plan_age_now = plan_age_of(snap, now)
        if self.plan_age_now is not None:
            self.plan_age_max = max(self.plan_age_max, self.plan_age_now)
        if not self.avoid_enable and self.plan_age_now is None:
            self.plan_age_now = 0.0
        scan_age = None if self.last_scan_t is None else (now - self.last_scan_t)
        dyn_cap = dyn.get('speed_cap')
        st = {'v_arc': min(self.min_speed_over_arc(idx, tgt), self.speed_max),
              'speed_max': self.speed_max,
              'plan_cap': float(snap_cap[idx]),
              'dyn_cap': None if dyn_cap is None else float(dyn_cap),
              'dyn_action': dyn_action, 'dyn_verified': dyn.get('motion_verified', False),
              'dyn_min_clear': float(dyn.get('min_clear', 9.9)),
              'dyn_held_s': dyn_held,
              'dyn_stop_hold_s': self.dynguard.stop_hold_s,
              'dyn_creep': self.dynguard.creep_speed,
              'tf_age': age, 'tf_slow': self.tf_slow, 'tf_stop': self.tf_stop,
              'tf_slow_factor': self.tf_slow_factor,
              'plan_age': self.plan_age_now,
              'plan_stop_after': self.plan_stop_after,
              'plan_slow_after': self.plan_slow_after,
              'plan_slow_factor': self.plan_slow_factor,
              'scan_age': scan_age, 'scan_stop_after': self.scan_stop_after,
              'rejoining': rejoining, 'rejoin_speed': min(self.rejoin_speed,
                  float(rejoin.get('speed',self.rejoin_speed)) if rejoin else self.rejoin_speed),
              'rejoin_reachable': (rejoin is None or bool(rejoin.get('reachable'))),
              'v_min': self.v_min, 'v_gain': self.v_gain,
              'estop': bool(self.estop), 'halted': bool(self.halted)}
        if (rejoining and rejoin is not None and rejoin.get('reachable')
                and snap is not None and snap.dynamic_obstacles):
            # The global-path speed verdict describes another trajectory. The
            # fixed-target rejoin was checked above and its FINAL speed is
            # checked again below against both acceleration models.
            st['dyn_action']='none'
            st['dyn_cap']=None
        v_cmd, stop_reasons = decide_speed(st)
        self.stop_reasons = stop_reasons
        plan_stale = 'plan_stale' in stop_reasons or 'no_plan' in stop_reasons
        slowed = age > self.tf_slow
        if stop_reasons and now - getattr(self, '_stop_log', 0.0) > 1.0:
            self._stop_log = now
            self.log('holding, stop reasons: %s' % ', '.join(stop_reasons))

        if avoid_now != getattr(self, '_was_avoiding', False):
            self.lat_i = 0.0
            self._was_avoiding = avoid_now
        i_gain = self.av_lat_i_gain if avoid_now else self.lat_i_gain
        i_clamp = self.av_lat_i_clamp if avoid_now else self.lat_i_clamp
        if abs(v_cmd) > 1e-3 and not self.estop and not rejoining:
            target_off = snap_off[idx]
            self.lat_i += -i_gain * (lat_err - target_off) * dt
            self.lat_i -= self.lat_i * (dt / max(self.lat_i_leak, 1e-3))
            self.lat_i = max(-i_clamp, min(i_clamp, self.lat_i))
        else:
            self.lat_i = 0.0

        kappa = kappa_pp + self.lat_i
        kappa = max(-self.kappa_max, min(self.kappa_max, kappa))
        max_step = self.kappa_rate * dt
        kappa = max(self.kappa_prev - max_step, min(self.kappa_prev + max_step, kappa))
        if abs(v_cmd) < 1e-6:
            kappa = 0.
        self.kappa_prev = kappa

        def check_actual_motion(speed,curvature,pursuit,deadline):
            if snap is None:
                return ''
            prefix='rejoin' if rejoining else 'dynamic' if snap.dynamic_obstacles else 'static'
            if snap.scan_t is None:
                return 'no_plan'
            horizon=self.rejoin_horizon if profile_rejoin else self.dynguard.horizon_s
            accel=float(self.cfg['limits']['a_long_max'])
            def rollout(initial,limited):
                if rejoining and not profile_rejoin:
                    return target_trajectory(self.checker,pose,(pursuit[3],pursuit[4]),
                        initial,curvature,horizon,require_reach=False,
                        v_target=speed if limited else None,accel=accel,deadline=deadline)
                return self.checker.rollout_fast(pose,initial,curvature,snap_off,horizon=horizon,
                    start_idx=idx,deadline=deadline,v_target=speed if limited else None,
                    accel=accel,initial_lat_i=self.lat_i,lookahead_speed=pursuit[0],
                    avoiding=avoid_now,integral_enabled=not profile_rejoin)
            trajectories=[rollout(speed,False),rollout(abs(self.v_meas),True)]
            if any(t is None for t in trajectories) or time.monotonic()>=deadline:
                return prefix+'_guard_timeout'
            motion_age=max(0.,time.time()-snap.scan_t)
            moving_safe=all(ob.moving_trajectory_safety(t,snap.dynamic_obstacles,self.body_len,
                        self.body_wid,self.dynguard.clear_min,motion_age)[0] for t in trajectories)
            obs_margin=self.rejoin_obs_margin if rejoining else self.planner.obs_clear_floor
            wall_margin=self.rejoin_margin if rejoining else self.planner.wall_clear_floor
            static_safe=True
            for trajectory in trajectories:
                oc,wc=trajectory_clearances(self.checker,trajectory,snap.obs_pts)
                if not rejoin_is_safe(oc,wc,obs_margin,wall_margin,
                                      cur_obs_clear=self.body_obs_clr):
                    static_safe=False
                    break
            if time.monotonic()>=deadline:
                return prefix+'_guard_timeout'
            if not moving_safe:
                return ('rejoin' if rejoining else 'dynamic')+'_actual_blocked'
            if not static_safe:
                return ('rejoin' if rejoining else 'static')+'_actual_blocked'
            return ''

        if v_cmd>1e-6:
            planned_speed=v_cmd
            selection_start=time.monotonic()
            # Preserve the existing 12ms raw-selection and 12ms final-motion
            # budgets cumulatively across candidates, not once per speed.
            raw_spent=motion_spent=0.
            candidates=sorted({min(v_cmd,max(self.v_min,v_cmd*f))
                                for f in (1.,.75,.5,.25)},reverse=True)
            failure='raw_guard_timeout'
            had_raw_failure=False
            v_cmd=0.
            for candidate in candidates:
                raw_start=time.monotonic()
                if raw_start-selection_start>=.024:
                    failure='command_guard_timeout'
                    break
                if raw_spent>=.012:
                    failure='raw_guard_timeout'
                    break
                for _ in range(3):
                    # Preserve the established normal controller's nominal
                    # speed reference when a guard reduces the output speed.
                    # Its preview distance is a control policy, not the speed
                    # being simulated: check_actual_motion explicitly uses
                    # this same reference with the actual candidate speed.
                    pursuit=(pursuit_at_speed(candidate) if profile_rejoin
                             else initial_pursuit)
                    if pursuit is None:
                        candidate=0.
                        break
                    candidate_state=dict(st,v_arc=min(
                        self.min_speed_over_arc(idx,pursuit[2]),self.speed_max))
                    allowed,reasons=decide_speed(candidate_state)
                    if reasons or allowed<=1e-6:
                        candidate=0.
                        break
                    if allowed>=candidate-1e-9:
                        break
                    candidate=allowed
                else:
                    candidate=0.
                if candidate<=1e-6:
                    failure='speed_target_blocked'
                    raw_spent+=time.monotonic()-raw_start
                    continue
                want=max(-self.kappa_max,min(self.kappa_max,pursuit[5]+self.lat_i))
                candidate_kappa=max(kappa_at_tick_start-max_step,
                                    min(kappa_at_tick_start+max_step,want))
                if raw_spent+time.monotonic()-raw_start>=.012:
                    failure='raw_guard_timeout'
                    break
                raw_safe,raw_reason=self.raw_scan_guard(candidate,candidate_kappa)
                raw_spent+=time.monotonic()-raw_start
                trace=dict(speed=candidate,kappa=candidate_kappa,reference=pursuit[0],
                           target=(pursuit[3],pursuit[4]),raw_reason=raw_reason,
                           raw_safe=bool(raw_safe))
                if getattr(self.args,'debug_plans',False):
                    self.last_command_candidates.append(trace)
                if raw_spent>=.012:
                    failure='raw_guard_timeout'
                    trace['selection_reason']=failure
                    break
                if not raw_safe:
                    failure=raw_reason or 'raw_guard_timeout'
                    had_raw_failure=True
                    continue
                motion_start=time.monotonic()
                failure=check_actual_motion(candidate,candidate_kappa,pursuit,
                                             motion_start+max(0.,.012-motion_spent))
                motion_spent+=time.monotonic()-motion_start
                trace['motion_reason']=failure
                if motion_spent>=.012:
                    failure=('rejoin' if rejoining else 'dynamic' if snap is not None
                             and snap.dynamic_obstacles else 'static')+'_guard_timeout'
                    trace['motion_reason']=failure
                    break
                if failure:
                    continue
                if time.monotonic()-selection_start>=.024:
                    failure='command_guard_timeout'
                    trace['selection_reason']=failure
                    break
                v_cmd=candidate
                v_ref,lookahead,tgt,tx,ty,kappa_pp=pursuit
                self.lookahead_now=lookahead
                self.kappa_prev=kappa=candidate_kappa
                break
            if v_cmd<=1e-6:
                stop_reasons.append(failure)
                if failure.startswith('raw_'):
                    self.queue_raw_debug(failure)
                kappa=0.
                self.kappa_prev=self.lat_i=0.
                if now-getattr(self,'_command_guard_log',0.)>1.:
                    self._command_guard_log=now
                    self.log('holding: final speed/steering candidate rejected (%s)' % failure)
            elif v_cmd<planned_speed-1e-6:
                self.command_speed_reductions=getattr(self,'command_speed_reductions',0)+1
                if had_raw_failure:
                    self.raw_speed_reductions=getattr(self,'raw_speed_reductions',0)+1

        if any(reason in ('blocked','dynamic_stop','rejoin_blocked','rejoin_actual_blocked',
                          'raw_obstacle','raw_guard_timeout','rejoin_guard_timeout',
                          'dynamic_actual_blocked','dynamic_guard_timeout',
                          'static_actual_blocked','static_guard_timeout','command_guard_timeout')
               for reason in stop_reasons):
            self.queue_control_debug(snap,pose,idx,kappa_at_tick_start,
                lat_i_at_tick_start,(tx,ty),rejoin_heading_error)
        v_cmd = self.publish_cmd(float(v_cmd), float(kappa))
        if abs(v_cmd) < 1e-6:
            self.kappa_prev = 0.
        if rejoining:
            self.state = 'rejoin'
        elif plan_stale:
            self.state = 'plan_stale'
        else:
            self.state = 'slow_tf' if slowed else 'run'
        self.record(pose, age, lat_err, head_err, kappa, v_cmd, kappa_pp)
        self.check_stall(now, v_cmd)

    def rejoin_pick_target(self, pose, lat_err, obs_pts=None, snap_off=None):
        if self.checker is None:
            return None
        n_ahead = max(4, int(round(self.rejoin_search_m / self.planner.mean_ds)))
        if obs_pts is None:
            obs_pts = np.empty((0, 2))
        best = None
        self.rejoin_rejects = 0
        deadline = time.monotonic() + 0.02
        for k in range(1, n_ahead):
            if time.monotonic() >= deadline:
                break
            i = (self.nearest_idx + k) % self.n_path
            offset = 0.0 if snap_off is None else float(snap_off[i])
            x = float(self.path_xy[i, 0] + self.path_normals[i, 0] * offset)
            y = float(self.path_xy[i, 1] + self.path_normals[i, 1] * offset)
            yaw = float(self.path_heading[i])
            fp = ob.footprint(x, y, yaw, self.body_len, self.body_wid, n_side=3)
            if float(self.field.clearance_pts(fp).min()) < self.rejoin_margin:
                continue
            dx, dy = x - pose[0], y - pose[1]
            along = dx * math.cos(pose[2]) + dy * math.sin(pose[2])
            if along <= 0.05:
                continue
            d = math.hypot(dx, dy)
            kappa_need = 0.0
            ly = -dx * math.sin(pose[2]) + dy * math.cos(pose[2])
            if d > 1e-6:
                kappa_need = abs(2.0 * ly / (d * d))
            if kappa_need > self.kappa_max:
                continue
            if self.checker is not None:
                try:
                    oc, wc = rejoin_path_clear(
                        self.checker, pose, (x, y), obs_pts,
                        v=max(self.rejoin_speed, abs(self.v_meas)),
                        kappa0=self.kappa_prev, horizon=self.rejoin_horizon,
                        dynamic_obstacles=self.recovery_dynamic,
                        age=getattr(self, 'recovery_dynamic_age',
                                    max(self.plan_age_now or 0.0, 0.0)), deadline=deadline)
                except Exception:
                    oc, wc = -1.0, -1.0
                if not rejoin_is_safe(oc, wc, self.rejoin_obs_margin,
                                      self.rejoin_margin,
                                      cur_obs_clear=self.body_obs_clr):
                    self.rejoin_rejects += 1
                    continue
            # A close first target can be reachable while the commanded speed
            # carries the car into an obstacle beyond it. Reject it here so a
            # later candidate is tried, instead of repeatedly selecting a target
            # which the final command guard must stop on every tick.
            guard = getattr(self, 'dynguard', None)
            cfg = getattr(self, 'cfg', {})
            if not rejoin_future_is_safe(
                    self.checker, pose, (x, y), obs_pts, self.rejoin_speed,
                    self.v_meas, self.kappa_prev,
                    getattr(guard, 'horizon_s', 2.), self.rejoin_obs_margin,
                    self.rejoin_margin, self.body_obs_clr,
                    dynamic_obstacles=self.recovery_dynamic,
                    dynamic_margin=getattr(guard, 'clear_min', .18),
                    age=getattr(self, 'recovery_dynamic_age',
                                max(self.plan_age_now or 0.0, 0.0)),
                    accel=float(cfg.get('limits', {}).get('a_long_max', .6)),
                    deadline=deadline):
                self.rejoin_rejects += 1
                continue
            best = (i, d, kappa_need)
            break
        return best

    def rejoin_tick(self, now, pose, lat_err, nominal_blocked=False, heading_error=0.):
        mag = abs(lat_err)
        self.max_lat_err_seen = max(self.max_lat_err_seen, mag)
        if not self.rejoin_armed:
            if mag < self.rejoin_clear:
                self.rejoin_armed = True
                self.log('rejoin recovery armed: first join at %.3f m' % lat_err)
            return None
        if self.rejoin_state == 'off':
            if mag < self.rejoin_trigger and not nominal_blocked:
                return None
            self.rejoin_state = 'forward'
            self.rejoin_profile_active=False
            self.rejoin_since = now
            self.lat_i = 0.0
            self.depart_events.append({'t': self.run_time(), 'lat_err': lat_err,
                                       'idx': self.nearest_idx})
            cause = 'blocked_plan' if nominal_blocked else 'tracking_error'
            self.log('REJOIN: %s, lateral error %.3f m, forward recovery at %.2f m/s'
                     % (cause, lat_err, self.rejoin_speed))
            self.rejoin_events.append({'t': self.run_time(), 'event': 'forward_start',
                                       'lat_err': lat_err, 'cause': cause})
        # Small tracking error cannot hand control back to a zero-speed plan.
        if (mag < self.rejoin_clear and not nominal_blocked
                and math.isfinite(heading_error)
                and abs(heading_error) <= getattr(self, 'rejoin_clear_heading', .25)):
            self.log('REJOIN: back on the path at %.3f m after %.1f s'
                     % (lat_err, now - self.rejoin_since))
            self.rejoin_events.append({'t': self.run_time(), 'event': 'cleared',
                                       'lat_err': lat_err,
                                       'heading_err': heading_error,
                                       'held_s': now - self.rejoin_since})
            self.rejoin_state = 'off'
            self.rejoin_profile_active=False
            self.rejoin_target = None
            self.lat_i = 0.0
            return None
        profile=False
        profile_speed=None
        tgt=None
        def check_profile():
            offset=getattr(self,'rejoin_snap_off',None)
            if offset is None or self.checker is None:
                return None
            deadline=time.monotonic()+.012
            for speed in sorted({min(self.rejoin_speed,max(getattr(self,'v_min',.1),
                    self.rejoin_speed*f)) for f in (1.,.75,.5,.25)},reverse=True):
                if time.monotonic()>=deadline:
                    break
                if profile_rejoin_is_safe(self.checker,pose,offset,self.nearest_idx,
                        speed,self.v_meas,self.kappa_prev,self.rejoin_horizon,
                        self.rejoin_obs_pts,self.rejoin_obs_margin,self.rejoin_margin,self.body_obs_clr,
                        dynamic_obstacles=self.recovery_dynamic,
                        dynamic_margin=self.dynguard.clear_min,age=self.recovery_dynamic_age,
                        accel=float(self.cfg['limits']['a_long_max']),
                        avoiding=self.rejoin_avoiding,deadline=deadline):
                    return speed
            return None
        # Once selected, keep following the verified route rather than switching
        # back to a nearby fixed target each tick. Re-prove it with this tick's
        # pose/plan/scan hypotheses; a previous proof never authorizes motion.
        was_profile=getattr(self,'rejoin_profile_active',False)
        if was_profile:
            profile_speed=check_profile()
            profile=profile_speed is not None
        if not profile:
            tgt=self.rejoin_pick_target(pose,lat_err,self.rejoin_obs_pts,
                                       self.rejoin_snap_off)
            if tgt is None and not was_profile:
                profile_speed=check_profile()
                profile=profile_speed is not None
        if profile != bool(was_profile):
            self.rejoin_events.append({'t':self.run_time(),
                'event':'profile_start' if profile else 'profile_end',
                'idx':self.nearest_idx,'speed':profile_speed})
        self.rejoin_profile_active=profile
        self.rejoin_target = None if tgt is None else tgt[0]
        moved = self.moved_window_m
        blocked = (tgt is None and not profile) or (moved >= 0.0 and moved <= self.motion_eps)
        if blocked:
            if self.rejoin_blocked_since is None:
                self.rejoin_blocked_since = now
        else:
            self.rejoin_blocked_since = None
        if self.rejoin_blocked_since is not None and \
                now - self.rejoin_blocked_since > self.rejoin_block_s:
            if self.allow_reverse:
                self.log('REJOIN: forward recovery blocked for %.1f s (%s), handing over '
                         'to the reverse recovery'
                         % (now - self.rejoin_blocked_since,
                            'no reachable target' if tgt is None else 'no measured motion'))
                self.rejoin_events.append({'t': self.run_time(),
                                           'event': 'handover_to_reverse',
                                           'lat_err': lat_err})
                self.rejoin_blocked_since = None
                self.rejoin_handovers += 1
                self.force_stuck = True
            elif now - getattr(self, '_norev_warn', 0.0) > 5.0:
                self._norev_warn = now
                self.log('REJOIN: forward recovery blocked for %.1f s and allow_reverse is '
                         'false for mode %s, holding'
                         % (now - self.rejoin_blocked_since, self.args.mode))
        if profile:
            return {'reachable':True,'profile':True,'speed':profile_speed}
        if tgt is None:
            return {'reachable': False}
        i, d, kn = tgt
        return {'reachable': True, 'idx': i, 'dist': d, 'kappa': kn}

    def stuck_tick(self, now, pose, snap, scan_age):
        self.stuck_v_cmd = 0.0
        if not self.stuck_enable:
            return False
        if not self.allow_reverse:
            if self.stop_run_start is None or now - self.stop_run_start < self.reverse_standstill_s:
                return False
            if now - getattr(self, '_norev_log', 0.0) > 5.0:
                self._norev_log = now
                esc = self.forward_escape_clear(pose, self.rejoin_obs_pts)
                if esc is not None and esc < self.escape_margin_m:
                    self.no_escape_events += 1
                    self.log('no progress, reverse disabled for mode %s, and no forward '
                             'arc clears %.3f m (best %.3f m): holding stopped'
                             % (self.args.mode, self.escape_margin_m, esc))
                else:
                    self.log('no progress but reverse is disabled for mode %s, forward '
                             'recovery only (best forward arc %s m)'
                             % (self.args.mode,
                                'unknown' if esc is None else '%.3f' % esc))
            return False
        if self.stuck_state == 'reversing':
            moved = abs(self.path_progress_m - self.stuck_from[0])
            back = math.hypot(pose[0] - self.stuck_from[1], pose[1] - self.stuck_from[2])
            abort = None
            left = max(0.0, self.reverse_target_m - back)
            swept = self.rear_swept_clear(pose, left + self.reverse_stop_dist_m,
                                          self.rejoin_obs_pts)
            if swept is not None and swept < self.escape_margin_m:
                abort = 'rear swept footprint down to %.3f m' % swept
            if self.plan_age_now is None or self.plan_age_now > self.plan_stop_after:
                abort = 'missing or stale plan'
            if scan_age is None or scan_age > self.scan_stop_after:
                abort = 'missing or stale scan'
            if snap is not None and snap.dyn.get('action', 'none') == 'stop':
                abort = 'dynamic obstacle requires a stop'
            if abort is not None:
                self.stuck_state = 'idle'
                self.stuck_since = None
                self.reverse_used_m += back
                self.reverse_aborts += 1
                self.halt()
                self.log('REVERSE ABORTED after %.2f m: %s' % (back, abort))
                self.stuck_events.append({'t': self.run_time(),
                                          'event': 'reverse_abort',
                                          'distance_m': back, 'reason': abort})
                self.stuck_v_cmd = 0.0
                self.stop_reasons = ['reverse_abort: ' + abort]
                return True
            if back >= self.reverse_target_m or now - self.stuck_since > 3.0:
                self.stuck_state = 'idle'
                self.stuck_since = None
                self.last_prog_t = now
                self.pose_hist = []
                self.kappa_prev = 0.0
                self.lat_i = 0.0
                self.reverse_used_m += back
                self.log('reverse finished after %.2f m, re-planning and restarting '
                         '(%.2f m of the %.2f m budget used)'
                         % (back, self.reverse_used_m, self.reverse_budget_m))
                self.stuck_events.append({'t': self.run_time(), 'event': 'reverse_done',
                                          'distance_m': back,
                                          'attempt': self.stuck_attempts})
                self.halt()
                return True
            self.publish_cmd(-self.stuck_rev_v, self.stuck_kappa_cmd)
            self.state = 'recover'
            self.stuck_v_cmd = -self.stuck_rev_v
            return True
        self.pose_hist.append((now, pose[0], pose[1]))
        keep_from = now - self.stuck_trigger * 2.0
        while len(self.pose_hist) > 2 and self.pose_hist[0][0] < keep_from:
            self.pose_hist.pop(0)
        oldest = None
        for e in self.pose_hist:
            if now - e[0] >= self.stuck_trigger:
                oldest = e
            else:
                break
        forced = self.force_stuck
        if self.plan_age_now is None or self.plan_age_now > self.plan_stop_after or \
                scan_age is None or scan_age > self.scan_stop_after:
            return False
        if oldest is None and not forced:
            return False
        held = self.stuck_trigger if oldest is None else (now - oldest[0])
        pose_moved = (oldest is not None and
                      math.hypot(pose[0] - oldest[1], pose[1] - oldest[2]) > self.stuck_eps)
        odom_moving = abs(self.v_meas) > self.motion_speed_eps
        if not forced and pose_moved and odom_moving:
            self.forward_blocked_since = None
            return False
        if self.forward_blocked_since is None:
            self.forward_blocked_since = now

        self.force_stuck = False
        if self.reverse_used_m >= self.reverse_budget_m:
            if now - getattr(self, '_stuck_warn', 0.0) > 5.0:
                self._stuck_warn = now
                self.log('STUCK: no progress for %.1f s but the %.2f m reverse budget is '
                         'spent (%.2f m used), forward recovery only'
                         % (held, self.reverse_budget_m, self.reverse_used_m))
            return False
        if self.stuck_attempts >= self.stuck_max:
            self.cycle_count += 1
            self.stuck_attempts = 0
            self.rejoin_armed = True
            self.rejoin_state = 'off'
            self.rejoin_blocked_since = None
            self.log('STUCK: %d attempts used, starting recovery cycle %d (replan with '
                     'relaxed margins, forward retry, then reverse; %.2f m of the %.2f m '
                     'reverse budget used)'
                     % (self.stuck_max, self.cycle_count, self.reverse_used_m,
                        self.reverse_budget_m))
        rear = self.rear_clearance(pose)
        if rear < self.stuck_rear_min:
            if now - getattr(self, '_stuck_warn', 0.0) > 5.0:
                self._stuck_warn = now
                self.log('STUCK: no progress for %.1f s but only %.2f m behind the car '
                         '(from the %s), under the %.2f m needed to reverse'
                         % (held, rear, getattr(self, 'rear_source', 'map'),
                            self.stuck_rear_min))
            return False
        esc = self.forward_escape_clear(pose, self.rejoin_obs_pts)
        escape_impossible = (esc is not None and esc < self.escape_margin_m)
        stand_s = 0.0 if self.stop_run_start is None else (now - self.stop_run_start)
        fire, why = reverse_gate(
            forward_exhausted=(forced or now - self.forward_blocked_since >= self.rejoin_block_s),
            escape_impossible=escape_impossible, standstill_s=stand_s,
            threshold_s=self.reverse_standstill_s,
            used_m=self.reverse_used_m, budget_m=self.reverse_budget_m)
        if not fire:
            if now - getattr(self, '_gate_log', 0.0) > 5.0:
                self._gate_log = now
                self.log('STUCK: reverse withheld (%s); best forward arc %s m'
                         % (why, 'unknown' if esc is None else '%.3f' % esc))
            return False
        step = reverse_distance(rear, self.reverse_stop_dist_m,
                                self.reverse_step_cap_m, self.reverse_used_m,
                                self.reverse_budget_m)
        if step <= 1e-3:
            if now - getattr(self, '_gate_log', 0.0) > 5.0:
                self._gate_log = now
                self.log('STUCK: reverse withheld, %.2f m behind leaves nothing after '
                         'the %.2f m stopping distance'
                         % (rear, self.reverse_stop_dist_m))
            return False
        if self.rear_swept_clear(pose, step + self.reverse_stop_dist_m,
                                 self.rejoin_obs_pts) < self.escape_margin_m:
            return False
        self.reverse_target_m = step
        self.forward_blocked_since = None
        self.stuck_attempts += 1
        self.pose_hist = []
        self.motion_hist = []
        self.rejoin_state = 'off'
        self.rejoin_blocked_since = None
        _side = self.obstacle_side(pose)
        self.stuck_kappa_cmd, self.stuck_steer_label, self.stuck_yaw_label = \
            reverse_steer(_side, self.stuck_rev_k)
        self.stuck_dir = -1.0 if _side > 0 else 1.0
        self.stuck_state = 'reversing'
        self.stuck_since = now
        self.stuck_from = (self.path_progress_m, pose[0], pose[1])
        self.log('REVERSE FIRED at %.1f s: standstill %.1f s, no forward arc clears '
                 '%.3f m (best %s m), %.2f m clear behind from the %s, reversing %.2f m '
                 'at %.2f m/s, commanded curvature %+.2f (%s by the curvature sign, '
                 'nose swings %s while reversing) (attempt %d/%d, '
                 '%.2f of %.2f m budget)'
                 % (self.run_time(), stand_s, self.escape_margin_m,
                    'unknown' if esc is None else '%.3f' % esc, rear,
                    getattr(self, 'rear_source', 'map'), step, self.stuck_rev_v,
                    self.stuck_kappa_cmd, self.stuck_steer_label,
                    self.stuck_yaw_label, self.stuck_attempts,
                    self.stuck_max, self.reverse_used_m, self.reverse_budget_m))
        self.stuck_events.append({'t': self.run_time(), 'event': 'reverse_start',
                                  'held_s': held, 'attempt': self.stuck_attempts,
                                  'rear_clear_m': rear,
                                  'source': getattr(self, 'rear_source', 'map')})
        self.reverse_events.append({'t': self.run_time(), 'rear_clear_m': rear,
                                    'standstill_s': stand_s,
                                    'best_forward_arc_m': esc,
                                    'target_m': step,
                                    'source': getattr(self, 'rear_source', 'map'),
                                    'obs_clear_at_start': None if not math.isfinite(
                                        self.obs_clear_now) else self.obs_clear_now})
        self.halt()
        return True

    def forward_escape_clear(self, pose, obs_pts):
        if self.checker is None or pose is None:
            return None
        ks = np.linspace(-self.kappa_max, self.kappa_max,
                         max(3, self.escape_samples))
        best = -1.0
        for k in ks:
            traj = []
            x, y, yaw = pose[0], pose[1], pose[2]
            n = 12
            ds = self.escape_probe_m / n
            for j in range(n):
                yaw = rl.wrap(yaw + float(k) * ds)
                x += math.cos(yaw) * ds
                y += math.sin(yaw) * ds
                traj.append(((j + 1) * ds / self.rejoin_speed, x, y, yaw))
            try:
                oc, wc = trajectory_clearances(
                    self.checker, traj, obs_pts, self.recovery_dynamic,
                    max(self.plan_age_now or 0.0, 0.0))
            except Exception:
                return None
            score = min(oc if math.isfinite(oc) else 9.9, wc)
            if score > best:
                best = score
        return best

    def rear_swept_clear(self, pose, dist, obs_pts):
        if self.checker is None or pose is None:
            return -1.0
        traj = [(0.0, *pose)]
        n = max(8, int(math.ceil(dist / 0.02)))
        ds = max(dist, 1e-3) / n
        x, y, yaw = pose
        kappa = self.stuck_kappa_cmd
        if self.stuck_state != 'reversing':
            kappa = reverse_steer(self.obstacle_side(pose), self.stuck_rev_k)[0]
        for j in range(n):
            x, y, yaw = integrate_arc(x, y, yaw, -ds, kappa)
            traj.append(((j + 1) * ds / self.stuck_rev_v, x, y, yaw))
        try:
            oc, wc = trajectory_clearances(
                self.checker, traj, obs_pts, self.recovery_dynamic,
                max(self.plan_age_now or 0.0, 0.0))
        except Exception:
            return -1.0
        return min(oc, wc)

    def rear_clearance(self, pose):
        if self.scan is not None:
            msg = self.scan
            r = np.asarray(msg.ranges, dtype=np.float64)
            ang = msg.angle_min + np.arange(len(r)) * msg.angle_increment
            back = np.abs(np.abs(ang) - math.pi) < math.radians(35.0)
            ok = back & np.isfinite(r) & (r > msg.range_min)
            if np.any(ok):
                self.rear_source = 'scan'
                return float(r[ok].min()) - 0.5 * self.body_len
        trail_d = self.trail_behind(pose)
        c, sn = math.cos(pose[2]), math.sin(pose[2])
        d = 0.0
        while d < 1.2:
            d += 0.05
            if not self.field.is_free(pose[0] - c * d, pose[1] - sn * d):
                break
        map_d = max(d - 0.5 * self.body_len, 0.0)
        if trail_d is not None and trail_d > map_d:
            self.rear_source = 'trail'
            return trail_d
        self.rear_source = 'map'
        return map_d

    def trail_behind(self, pose):
        if len(self.trail) < 3:
            return None
        c, sn = math.cos(pose[2]), math.sin(pose[2])
        best = None
        for (x, y) in reversed(self.trail):
            dx, dy = x - pose[0], y - pose[1]
            along = dx * c + dy * sn
            lat = -dx * sn + dy * c
            if along < -0.02 and abs(lat) < 0.5 * self.body_wid + 0.15:
                best = -along
            elif best is not None and along > 0.05:
                break
        return best

    def obstacle_side(self, pose):
        best = 0.0
        bd = 1e9
        for t in self.tracker.static_points(time.time()):
            d = math.hypot(t.x[0] - pose[0], t.x[1] - pose[1])
            if d < bd:
                bd = d
                nrm = self.path_normals[self.nearest_idx]
                best = ((t.x[0] - self.path_xy[self.nearest_idx, 0]) * nrm[0] +
                        (t.x[1] - self.path_xy[self.nearest_idx, 1]) * nrm[1])
        return best

    def settle_pending(self, now):
        if not hasattr(self, '_settle_t0'):
            self._settle_t0 = now
        return (now - self._settle_t0) < float(self.sck.get('settle_s', 3.0))

    def measured_motion(self, now):
        p = self.pose
        if p is None:
            return 0.0
        self.motion_hist.append((now, p[0], p[1]))
        while len(self.motion_hist) > 2 and self.motion_hist[0][0] < now - self.motion_window:
            self.motion_hist.pop(0)
        if len(self.motion_hist) < 2 or (now - self.motion_hist[0][0]) < 0.3:
            return None
        o = self.motion_hist[0]
        return math.hypot(p[0] - o[1], p[1] - o[2])

    def check_stall(self, now, v_cmd):
        moved = self.measured_motion(now)
        odom_moving = abs(self.v_meas) > self.motion_speed_eps
        if moved is None:
            moving = odom_moving
        else:
            moving = (moved > self.motion_eps) and odom_moving
        self.moved_window_m = -1.0 if moved is None else moved
        if moving:
            if self.stop_run_start is not None:
                self.max_stop_s = max(self.max_stop_s, now - self.stop_run_start)
                self.stop_run_start = None
        else:
            if self.stop_run_start is None:
                self.stop_run_start = now
            self.max_stop_s = max(self.max_stop_s, now - self.stop_run_start)
            if (now - self.stop_run_start) > self.stuck_hard_limit and \
                    self.stuck_state != 'reversing' and \
                    now - getattr(self, '_hard_log', 0.0) > 5.0:
                self._hard_log = now
                self.log('standstill has lasted %.1f s, past the %.1f s supervisor limit'
                         % (now - self.stop_run_start, self.stuck_hard_limit))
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
            'state': self.state, 'stop_reasons': ';'.join(self.stop_reasons),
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
            'align_dx': round(float(self.last_align.get('dx', 0.0)), 4),
            'align_dy': round(float(self.last_align.get('dy', 0.0)), 4),
            'align_dyaw': round(float(self.last_align.get('dyaw', 0.0)), 5),
            'align_q': round(float(self.last_align.get('quality', 0.0)), 4),
            'yaw_sigma': round(float(self.yaw_sigma), 5),
            'detect_range': round(float(self.cur_detect_range), 3),
            'n_tracks': self.n_tracks, 'n_static': self.n_static,
            'n_dynamic': self.n_dynamic,
            'obs_clear': None if not math.isfinite(self.obs_clear_now)
            else round(self.obs_clear_now, 4),
            'wall_clear': None if not math.isfinite(self.wall_clear_now)
            else round(self.wall_clear_now, 4),
            'dyn_action': self.dyn.get('action', 'none'),
            'dyn_clear': None if not math.isfinite(self.dyn.get('min_clear', float('inf')))
            else round(float(self.dyn['min_clear']), 4),
            'stuck_state': self.stuck_state,
            'progress_m': round(float(self.path_progress_m), 3),
            'plan_age': None if self.plan_age_now is None
            else round(float(self.plan_age_now), 4),
            'rtf': round(float(self.rtf), 3),
            'amcl_ms': round(float(self.amcl_ms), 1),
            'scan_valid_frac': round(float(self.scan_valid_frac), 4),
            'scan_below_min': self.scan_below_min,
            'scan_near_m': round(float(self.scan_near_m), 4),
            'body_wall_clr': round(float(self.body_wall_clr), 4),
            'relax_stage': self.relax_stage_now,
            'scan_ms': round(float(self.scan_ms), 2),
            'plan_ms': round(float(self.plan_ms), 2),
            'plan_age': None if self.plan_age_now is None
            else round(float(self.plan_age_now), 4),
            'rtf': round(float(self.rtf), 3),
            'amcl_ms': round(float(self.amcl_ms), 1),
            'loop_dt': round(float(self.loop_dt), 4),
            'idx_jump': self.idx_jump,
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
    blockers = []
    verdict = str(meta.get('verdict') or '').upper()
    if verdict != 'PASS':
        blockers.append('the global path build verdict is %s, not PASS' % verdict)
    if meta.get('geometry_version') != 'cell-centres-v1':
        blockers.append('path geometry convention missing or obsolete; rebuild the path')
    for axis,default in (('length',.322),('width',.220)):
        actual=float(cfg.get('body',{}).get(('sim_' if session.sim else '')+axis+'_m',default))
        try:
            planned=float(meta.get('body_'+axis+'_m',float('nan')))
        except (TypeError,ValueError):
            planned=float('nan')
        if not math.isfinite(planned) or planned+1e-6<actual:
            blockers.append('path body %s is missing or smaller than current %.3f m; rebuild the path'
                            % (axis,actual))
    for key in ('map_sha256', 'map_yaml_sha256'):
        if not meta.get(key):
            blockers.append('path is missing %s; rebuild the path' % key)
    free, occ, res, origin, image_path = rl.load_map(map_yaml)
    try:
        now_hash = rl.file_sha256(image_path)
        if meta.get('map_sha256') and now_hash != meta['map_sha256']:
            blockers.append('the map image changed since the path was built '
                            '(path %s, disk %s)'
                            % (meta['map_sha256'][:16], now_hash[:16]))
    except OSError:
        pass
    try:
        yaml_hash = rl.file_sha256(map_yaml)
        if meta.get('map_yaml_sha256') and yaml_hash != meta['map_yaml_sha256']:
            blockers.append('the map metadata changed since the path was built '
                            '(path %s, disk %s); resolution or origin may differ'
                            % (meta['map_yaml_sha256'][:16], yaml_hash[:16]))
    except OSError:
        pass
    if blockers:
        print('')
        for b in blockers:
            print('  REFUSING TO START: %s' % b)
        print('  rebuild with precompute_real.py, or pass --force to override')
        if not args.force:
            raise SystemExit(2)
        print('  --force given, continuing anyway')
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
    ap.add_argument('--mode', choices=['q1', 'q2', 'q3', 'race'], default='q1')
    ap.add_argument('--map-name', default='track_real')
    ap.add_argument('--map-yaml', default=None)
    ap.add_argument('--path-npz', default=None)
    ap.add_argument('--laps', type=int, default=0, help='stop after this many laps (0 = never)')
    ap.add_argument('--duration', type=float, default=None, help='stop after this many seconds')
    ap.add_argument('--stall-timeout', type=float, default=0.0,
                    help='end the run when the robot has not moved for this long')
    ap.add_argument('--force', action='store_true', help='start even when the self check fails')
    ap.add_argument('--no-avoid', action='store_true', help='disable obstacle avoidance')
    ap.add_argument('--allow-reverse', action='store_true',
                    help='permit the reverse recovery as a last resort in q1-q3; '
                         'refused in race mode')
    ap.add_argument('--odom-topic', default=None, help='odometry topic for the measured speed')
    ap.add_argument('--gt-topic', default='/odom',
                    help='sim only: ground-truth pose topic for the localization error log')
    ap.add_argument('--plan-slowdown', type=int, default=1,
                    help='multiply the planner cost by N to imitate a slower CPU')
    ap.add_argument('--debug-plans', action='store_true',
                    help='save a bounded set of infeasible planning inputs for offline diagnosis')
    ap.add_argument('--threads', type=int, default=4,
                    help='executor threads (control, sensors and planning run separately)')
    args = ap.parse_args()
    if args.allow_reverse and not reverse_allowed(args.mode, True):
        ap.error('--allow-reverse is only supported in q1, q2 and q3')
    if args.timeout is None:
        args.timeout = 900.0
    session = diaglib.Session(args, 'race_node_real --mode %s' % args.mode, drives=True)

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    _stop_box = {}

    def _on_term(signum, frame):
        # A Python signal can interrupt this very thread while it owns out_lock.
        # Only set flags here; the normal finally path handles ROS and locks.
        _stop_box['signal'] = signum
        nd = _stop_box.get('node')
        if nd is not None:
            nd.finished = True
            nd.halted = True

    signal.signal(signal.SIGTERM, _on_term)
    signal.signal(signal.SIGINT, _on_term)
    probe = rclpy.create_node('race_node_real_probe')
    if session.sim:
        probe.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    t_end = time.time() + 4.0
    while time.time() < t_end and not _stop_box.get('signal'):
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
    if _stop_box.get('signal'):
        rclpy.shutdown()
        return 128 + _stop_box['signal']

    bundle = load_bundle(session, args)
    if bundle is None:
        rclpy.shutdown()
        return 2
    bundle['odom_topic'] = odom_topic

    node = RaceNodeReal(session, args, bundle)
    _stop_box['node'] = node
    if _stop_box.get('signal'):
        node.finished = True
        node.halted = True
    print('executor: %d threads, control timer %.0f Hz on its own callback group, '
          'scan and planner on another; plan slowdown x%d'
          % (max(2, args.threads), node.rate_hz, node.plan_slowdown))
    executor = MultiThreadedExecutor(num_threads=max(2, args.threads))
    executor.add_node(node)
    def spin_executor():
        try:
            executor.spin()
        except Exception as exc:
            node.exit_reason = 'callback error: %s: %s' % (type(exc).__name__,exc)
            node.finished = True
            try:
                node.request_stop(node.exit_reason)
            except Exception:
                pass
            traceback.print_exc()
    spinner = threading.Thread(target=spin_executor, daemon=True)
    spinner.start()
    try:
        while spinner.is_alive() and not node.finished:
            time.sleep(0.05)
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
        if _stop_box.get('signal'):
            node.exit_reason = 'signal %d' % _stop_box['signal']
        try:
            node.finished = True
            node.kb.stop()
            node.kb.join(timeout=1.)
            with node.out_lock:
                node.halted = True
            try:
                node.timer.cancel()
                node.scan_timer.cancel()
            except Exception:
                pass
            for _ in range(10):
                node.halt()
                time.sleep(0.01)
        except Exception:
            pass
        try:
            executor.shutdown(timeout_sec=2.0)
        except Exception:
            pass
        try:
            node.halt(3)
            print('last published command: %s' % (node.last_cmd,))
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
    if _stop_box.get('signal'):
        return 128 + _stop_box['signal']
    if (report.get('exit_reason') or '').startswith(('callback error:', 'planner error:')):
        return 2
    if args.laps:
        return 0 if report['lap_count'] >= args.laps else 1
    return 0 if report.get('selfcheck_ok') else 1


def summarize(session, args, node):
    loc_err = [e for e, _ in node.loc_err]
    loc_yaw = [y for _, y in node.loc_err]
    sc = getattr(node, 'selfcheck_result', {'fails': ['never reached the self check'], 'notes': []})
    report = {
        'model': session.model, 'hostname': session.host, 'config': session.cfg_path,
        'date': time.strftime('%Y-%m-%dT%H:%M:%S'), 'sim': session.sim, 'mode': args.mode,
        'map_name': args.map_name, 'path_meta': node.meta,
        'exit_reason': node.exit_reason, 'run_time_s': node.run_time(),
        'last_command': node.last_cmd,
        'started_wall_time': node.start_time, 'ended_wall_time': time.time(),
        'lap_count': node.lap_count, 'laps': node.laps,
        'laps_requested': args.laps,
        'selfcheck': sc, 'selfcheck_ok': not sc['fails'], 'forced': bool(args.force),
        'speed_max': node.speed_max, 'a_lat_max': node.a_lat_mode,
        'effective_kappa_max': node.kappa_max,
        'configured_kappa_max': session.cfg.get('race',{}).get('control',{}).get('kappa_max'),
        'avoid_enable': node.avoid_enable,
        'obs_untrusted_at_end': node.obs_untrusted,
        'obs_max_cells': node.obs_max_cells,
        'body_footprint': {'length': node.body_len, 'width': node.body_wid,
                           'source': 'simulator model' if session.sim else 'real vehicle'},
        'max_stop_s': node.max_stop_s,
        'stuck_attempts': node.stuck_attempts,
        'stuck_events': node.stuck_events,
        'allow_reverse': node.allow_reverse,
        'detect_first_m': node.detect_first,
        'detect_confirm_m': node.detect_confirm,
        'detect_pairs': node.detect_pairs,
        'kappa_gate_rejects': getattr(node.planner, 'kappa_reject', 0),
        'kappa_gate_enabled': bool(getattr(node.planner, 'kappa_gate', False)),
        'lookahead_floor_enabled': bool(node.ld_floor_enable),
        'lookahead_floor_m': node.ld_floor,
        'reverse_count': len(node.reverse_events),
        'reverse_used_m': node.reverse_used_m,
        'reverse_aborts': node.reverse_aborts,
        'reverse_step_cap_m': node.reverse_step_cap_m,
        'no_forward_escape_events': node.no_escape_events,
        'allow_reverse_requested': bool(getattr(node.args, 'allow_reverse', False)),
        'reverse_budget_m': node.reverse_budget_m,
        'recovery_cycles': node.cycle_count,
        'reverse_events': node.reverse_events,
        'reverse_min_obs_clear_m': min(
            [e['obs_clear_at_start'] for e in node.reverse_events
             if e.get('obs_clear_at_start') is not None], default=None),
        'rejoin_events': node.rejoin_events,
        'rejoin_rejected_targets': node.rejoin_rejects_total,
        'rejoin_count': sum(1 for e in node.rejoin_events
                            if e['event'] == 'forward_start'),
        'rejoin_cleared': sum(1 for e in node.rejoin_events if e['event'] == 'cleared'),
        'rejoin_handovers': node.rejoin_handovers,
        'depart_events': node.depart_events,
        'depart_over_0_6_m': sum(1 for e in node.depart_events
                                 if abs(e['lat_err']) > 0.6),
        'max_lat_err_seen': node.max_lat_err_seen,
        'ghost_avoid_events': node.ghost_avoid_events,
        'plan_vs_rollout_gap': {
            'n': len(node.plan_clear_gap),
            'mean': diaglib.mean(node.plan_clear_gap) if node.plan_clear_gap else None,
            'max': max(node.plan_clear_gap) if node.plan_clear_gap else None,
        },
        'rollout_enabled': node.rollout_enable,
        'relax_stats': dict(node.planner.relax_stats),
        'relax_min_obs_clear': node.relax_min_obs_clear,
        'plan_slowdown': node.plan_slowdown,
        'raw_speed_reductions': getattr(node,'raw_speed_reductions',0),
        'command_speed_reductions': getattr(node,'command_speed_reductions',0),
        'threads': max(2, args.threads),
        'ctl_dt_max': node.ctl_dt_max,
        'ctl_late_count': node.ctl_late_count,
        'tick_dt_max': node.tick_dt_max,
        'tick_late': node.tick_late,
        'tick_dt_p99': (sorted(node.tick_hist)[int(0.99 * (len(node.tick_hist) - 1))]
                        if node.tick_hist else None),
        'tick_count': len(node.tick_hist),
        'plan_age_max': node.plan_age_max,
        'tf_age_max': node.tf_age_max,
        'scan_cb_overruns': node.scan_cb_overruns,
        'rtf_min': None if node.rtf_min > 9.0 else node.rtf_min,
        'amcl_interval_ms_max': node.amcl_ms_max,
        'scan_ms_max': node.scan_ms_max,
        'plan_ms_max': node.plan_ms_max,
        'align': {
            'frames': len(node.align_log),
            'applied_frac': (sum(1 for a in node.align_log if a['applied'])
                             / max(len(node.align_log), 1)),
            'quality_mean': diaglib.mean([a['q'] for a in node.align_log]),
            'abs_dx_mean': diaglib.mean([abs(a['dx']) for a in node.align_log]),
            'abs_dy_mean': diaglib.mean([abs(a['dy']) for a in node.align_log]),
            'abs_dyaw_mean': diaglib.mean([abs(a['dyaw']) for a in node.align_log]),
            'abs_dx_max': max([abs(a['dx']) for a in node.align_log], default=0.0),
            'abs_dyaw_max': max([abs(a['dyaw']) for a in node.align_log], default=0.0),
            'yaw_sigma_mean': diaglib.mean([a['yaw_sigma'] for a in node.align_log]),
        },
        'tracks_seen': ob.Track._next_id - 1,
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
        'scan_tf_missing': node.scan_tf_missing,
        'lidar_mount': {'x': node.lidar_x, 'y': node.lidar_y,
                        'yaw': node.lidar_yaw, 'from_tf': node.lidar_from_tf},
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
    bf = r.get('body_footprint') or {}
    L.append('- body footprint %s x %s m (%s)'
             % (f(bf.get('length'), 3), f(bf.get('width'), 3), bf.get('source')))
    al = r.get('align') or {}
    L.append('- scan-map alignment: %s frames, applied %s of them, mean quality %s'
             % (al.get('frames'), f(100.0 * (al.get('applied_frac') or 0.0), 0) + '%',
                f(al.get('quality_mean'))))
    L.append('  - correction magnitude: mean |dx| %s m, |dy| %s m, |dyaw| %s rad; '
             'max |dx| %s m, |dyaw| %s rad'
             % (f(al.get('abs_dx_mean'), 4), f(al.get('abs_dy_mean'), 4),
                f(al.get('abs_dyaw_mean'), 5), f(al.get('abs_dx_max'), 4),
                f(al.get('abs_dyaw_max'), 5)))
    L.append('  - mean yaw uncertainty used for the wall threshold: %s rad (%s deg)'
             % (f(al.get('yaw_sigma_mean'), 5),
                f(math.degrees(al.get('yaw_sigma_mean') or 0.0), 2)))
    L.append('- tracks created: %s; ghost-driven avoidance events: %s'
             % (r.get('tracks_seen'), r.get('ghost_avoid_events')))
    L.append('- longest standstill %s s, stuck recovery attempts %s'
             % (f(r.get('max_stop_s'), 2), r.get('stuck_attempts')))
    L.append('- rejoin recoveries: %s triggered, %s cleared, %s handed over to reverse; '
             'departures past 0.6 m: %s'
             % (r.get('rejoin_count'), r.get('rejoin_cleared'),
                r.get('rejoin_handovers'), r.get('depart_over_0_6_m')))
    L.append('- reverse: allowed %s, %s manoeuvres, %s m of the %s m budget used, '
             '%s recovery cycles, nearest obstacle at a reverse start %s m'
             % (r.get('allow_reverse'), r.get('reverse_count'),
                f(r.get('reverse_used_m'), 2), f(r.get('reverse_budget_m'), 2),
                r.get('recovery_cycles'), f(r.get('reverse_min_obs_clear_m'), 3)))
    rs = r.get('relax_stats') or {}
    if rs:
        L.append('- margin relaxation used: %s'
                 % ', '.join('%s x%d' % (k, v) for k, v in sorted(rs.items())))
        mc = r.get('relax_min_obs_clear') or {}
        if mc:
            L.append('  - closest obstacle clearance while relaxed: %s'
                     % ', '.join('%s %s m' % (k, f(v, 4)) for k, v in sorted(mc.items())))
    else:
        L.append('- margin relaxation never needed (every segment solved at stage 0)')
    L.append('- scan callback max %s ms, plan() max %s ms, plan slowdown x%s'
             % (f(r.get('scan_ms_max'), 1), f(r.get('plan_ms_max'), 1),
                r.get('plan_slowdown')))
    L.append('- control timer: max period %s s, p99 %s s, %s of %s ticks late; '
             'plan age max %s s; tf age max %s s'
             % (f(r.get('tick_dt_max'), 3), f(r.get('tick_dt_p99'), 3),
                r.get('tick_late'), r.get('tick_count'),
                f(r.get('plan_age_max'), 3), f(r.get('tf_age_max'), 3)))
    L.append('- simulator: worst real-time factor %s, slowest /amcl_pose interval %s ms, '
             'scan callback overruns %s'
             % (f(r.get('rtf_min'), 3), f(r.get('amcl_interval_ms_max'), 0),
                r.get('scan_cb_overruns')))
    if r.get('stuck_events'):
        for e in r['stuck_events']:
            L.append('  - %7.2f s  %s' % (e['t'], e))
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
