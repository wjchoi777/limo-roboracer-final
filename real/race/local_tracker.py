#!/usr/bin/env python3
"""Odometry plus a narrow scan-to-map match, in place of AMCL on a known start.

The match only ever searches a small window around the odometry prediction, so a
pose cannot jump to a distant look-alike stretch of a narrow ring track.
Publishes map->odom and /amcl_pose so the race node runs unchanged.
"""
import argparse
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'diag'))

import racelib as rl
import obstacles as ob


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def fit_cost(dist, cap, keep=0.7):
    d = np.sort(np.minimum(np.asarray(dist, dtype=float), cap))
    n = max(1, int(len(d) * keep))
    return float(np.mean(d[:n]))


def scan_points(laser, ranges, angle_min, angle_inc, range_min, range_max):
    r = np.asarray(ranges, dtype=np.float64)
    ang = angle_min + np.arange(len(r)) * angle_inc
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    a = laser[2] + ang[ok]
    return np.stack([laser[0] + r[ok] * np.cos(a), laser[1] + r[ok] * np.sin(a)], axis=1)


class LocalTracker:
    """map->odom kept by small scan-match corrections around odometry."""

    def __init__(self, field, align_cfg, lidar=(0.0, 0.0, 0.0), gain=0.5,
                 sxy0=0.02, syaw0=0.01, sxy_per_m=0.05, syaw_per_m=0.03,
                 confirm_m=0.05, reseed_jump_m=0.5):
        self.aligner = ob.ScanAligner(field, align_cfg)
        self.confirm_m = float(confirm_m)
        self.reseed_jump_m = float(reseed_jump_m)
        self.last_cost = None
        self.refused_seeds = 0
        self.confirms = 0
        self.costs = []
        self.lidar = tuple(float(v) for v in lidar)
        self.gain = float(gain)
        self.sxy0, self.syaw0 = float(sxy0), float(syaw0)
        self.sxy_per_m, self.syaw_per_m = float(sxy_per_m), float(syaw_per_m)
        self.T_mo = None
        self.last_odom = None
        self.blind_m = 0.0
        self.updates = 0
        self.applied = 0
        self.last = {}

    def seed(self, map_pose, odom_pose):
        self.T_mo = compose(tuple(map_pose), inverse(tuple(odom_pose)))
        self.last_odom = tuple(odom_pose)
        self.blind_m = 0.0

    def match_cost(self, base, ranges, angle_min, angle_inc, range_min, range_max):
        laser = compose(base, self.lidar)
        pts = scan_points(laser, ranges, angle_min, angle_inc, range_min, range_max)
        if len(pts) < self.aligner.min_points:
            return None
        b = self.aligner._boundary_abs(pts[:, 0], pts[:, 1])
        return fit_cost(b, self.aligner.wall_band)

    def offer_seed(self, map_pose, odom_pose, driving=False):
        """Take a seed, except one far from the current pose while the car is racing."""
        if self.T_mo is None:
            self.seed(map_pose, odom_pose)
            return True, 'first seed'
        cur = compose(self.T_mo, tuple(odom_pose))
        jump = math.hypot(map_pose[0] - cur[0], map_pose[1] - cur[1])
        if driving and jump > self.reseed_jump_m:
            self.refused_seeds += 1
            return False, 'seed %.2f m away refused while racing' % jump
        self.seed(map_pose, odom_pose)
        return True, 'seed %.2f m away taken' % jump

    def summary(self):
        c = np.asarray(self.costs, dtype=float)
        pct = (', fit p50 %.3f p90 %.3f p99 %.3f m' % tuple(np.percentile(c, [50, 90, 99]))
               if len(c) else '')
        return ('%d updates, %d applied, %d confirmed, %d seeds refused%s'
                % (self.updates, self.applied, self.confirms, self.refused_seeds, pct))

    def pose(self, odom_pose):
        return None if self.T_mo is None else compose(self.T_mo, tuple(odom_pose))

    def covariance(self):
        sxy = self.sxy0 + self.sxy_per_m * self.blind_m
        syaw = self.syaw0 + self.syaw_per_m * self.blind_m
        return sxy * sxy, syaw * syaw

    def update(self, odom_pose, ranges, angle_min, angle_inc, range_min, range_max):
        if self.T_mo is None:
            return None
        odom_pose = tuple(odom_pose)
        if self.last_odom is not None:
            self.blind_m += math.hypot(odom_pose[0] - self.last_odom[0],
                                       odom_pose[1] - self.last_odom[1])
        self.last_odom = odom_pose
        base = compose(self.T_mo, odom_pose)
        laser = compose(base, self.lidar)
        pts = scan_points(laser, ranges, angle_min, angle_inc, range_min, range_max)
        dx, dy, dyaw, q = self.aligner.align(pts, (laser[0], laser[1]))
        applied = bool(self.aligner.last.get('applied'))
        self.updates += 1
        if applied:
            g = self.gain
            gx, gy, gr = g * dx, g * dy, g * dyaw
            c, s = math.cos(gr), math.sin(gr)
            bx = laser[0] + c * (base[0] - laser[0]) - s * (base[1] - laser[1]) + gx
            by = laser[1] + s * (base[0] - laser[0]) + c * (base[1] - laser[1]) + gy
            base = (bx, by, wrap(base[2] + gr))
            self.T_mo = compose(base, inverse(odom_pose))
            self.blind_m = 0.0
            self.applied += 1
        b = self.aligner._boundary_abs(pts[:, 0], pts[:, 1]) if len(pts) else np.zeros(0)
        if applied:
            c_, s_ = math.cos(gr), math.sin(gr)
            rx = laser[0] + c_ * (pts[:, 0] - laser[0]) - s_ * (pts[:, 1] - laser[1]) + gx
            ry = laser[1] + s_ * (pts[:, 0] - laser[0]) + c_ * (pts[:, 1] - laser[1]) + gy
            b = self.aligner._boundary_abs(rx, ry) if len(pts) else b
        self.last_cost = (fit_cost(b, self.aligner.wall_band)
                          if len(b) >= self.aligner.min_points else None)
        if self.last_cost is not None:
            if len(self.costs) < 20000:
                self.costs.append(self.last_cost)
            if self.last_cost <= self.confirm_m:
                self.blind_m = 0.0
                self.confirms += 1
        cxy, cyaw = self.covariance()
        self.last = {'dx': dx, 'dy': dy, 'dyaw': dyaw, 'quality': q, 'applied': applied,
                     'points': int(self.aligner.last.get('points', 0)), 'cost': self.last_cost}
        return {'pose': base, 'cov_xy': cxy, 'cov_yaw': cyaw, 'quality': q, 'applied': applied}


def race_driving(state_text):
    kv = dict(part.split('=', 1) for part in str(state_text).split() if '=' in part)
    try:
        return (int(kv.get('started', 0)) == 1 and int(kv.get('estop', 0)) == 0
                and int(kv.get('halted', 0)) == 0)
    except ValueError:
        return False


def load_field(map_yaml, cfg, start_xy=None):
    free, occ, res, origin, _ = rl.load_map(map_yaml)
    hole = float(cfg.get('race', {}).get('map', {}).get('hole_fill_max_m2', 1.2))
    drivable = rl.drivable_mask(free, occ, res, origin, start_xy, hole_fill_max_m2=hole)
    return rl.WallField(drivable, res, origin, max_dist=4.0)


def tracker_cfg(cfg):
    o2 = cfg.get('race', {}).get('obs2', {})
    lt = cfg.get('race', {}).get('localization', {}).get('local_tracker', {})
    align = dict(o2.get('align', {}))
    align.update(lt.get('align', {}))
    return align, lt


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--map-yaml', required=True)
    ap.add_argument('--config', default=os.path.join(os.path.dirname(HERE), 'config', 'robot.yaml'))
    ap.add_argument('--path-npz', default=None)
    ap.add_argument('--initial-pose', default=None, help='x,y,yaw in the map frame')
    ap.add_argument('--rate', type=float, default=30.0)
    ap.add_argument('--use-sim-time', action='store_true')
    ap.add_argument('--odom-frame', default='odom', help='odometry frame to correct, as AMCL odom_frame_id')
    args, _ = ap.parse_known_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy,
                           QoSReliabilityPolicy, qos_profile_sensor_data)
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener, TransformBroadcaster
    from tf2_ros import LookupException, ConnectivityException, ExtrapolationException

    with open(args.config) as fh:
        cfg = yaml.safe_load(fh) or {}
    align, lt = tracker_cfg(cfg)
    start_xy = None
    if args.path_npz:
        start_xy = tuple(np.load(args.path_npz)['path_xy'][0])
    elif args.initial_pose:
        start_xy = tuple(float(v) for v in args.initial_pose.split(',')[:2])
    field = load_field(args.map_yaml, cfg, start_xy)
    scan_topic = cfg.get('topics', {}).get('scan', '/scan')
    latched = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=1)

    rclpy.init()
    node = Node('local_tracker')
    if args.use_sim_time:
        node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    buf = Buffer()
    TransformListener(buf, node)
    bc = TransformBroadcaster(node)
    pub = node.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', latched)
    st = {'tracker': None, 'pending': None, 'lidar': None, 'scan_frame': None, 'driving': False}

    def yaw_of(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def lookup(target, source, stamp):
        try:
            tr = buf.lookup_transform(target, source, stamp)
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None
        t = tr.transform.translation
        return (float(t.x), float(t.y), yaw_of(tr.transform.rotation))

    def odom_at(stamp):
        p = lookup(args.odom_frame, 'base_link', stamp)
        return p if p is not None else lookup(args.odom_frame, 'base_link', rclpy.time.Time())

    def ensure_tracker(frame):
        if st['tracker'] is not None:
            return True
        lid = lookup('base_link', frame, rclpy.time.Time())
        if lid is None:
            return False
        st['tracker'] = LocalTracker(field, align, lidar=lid, gain=float(lt.get('gain', 0.5)),
                                     confirm_m=float(lt.get('confirm_m', 0.05)),
                                     reseed_jump_m=float(lt.get('reseed_jump_m', 0.5)),
                                     sxy_per_m=float(lt.get('sxy_per_m', 0.05)),
                                     syaw_per_m=float(lt.get('syaw_per_m', 0.03)))
        if args.initial_pose and st['pending'] is None:
            st['pending'] = tuple(float(v) for v in args.initial_pose.split(','))
        return True

    def publish_pose(pose, cxy, cyaw, stamp):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = stamp
        m.pose.pose.position.x, m.pose.pose.position.y = float(pose[0]), float(pose[1])
        m.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
        m.pose.pose.orientation.w = math.cos(pose[2] / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = float(cxy)
        cov[35] = float(cyaw)
        m.pose.covariance = cov
        pub.publish(m)

    def on_initial(msg):
        p = msg.pose.pose
        st['pending'] = (float(p.position.x), float(p.position.y), yaw_of(p.orientation))
        node.get_logger().info('initial pose %.3f %.3f %.3f' % st['pending'])

    def on_state(msg):
        st['driving'] = race_driving(msg.data)

    def on_scan(msg):
        if not ensure_tracker(msg.header.frame_id.lstrip('/')):
            return
        tk = st['tracker']
        odom = odom_at(msg.header.stamp)
        if odom is None:
            return
        if st['pending'] is not None:
            ok, why = tk.offer_seed(st['pending'], odom, driving=st['driving'])
            node.get_logger().info(why)
            st['pending'] = None
        out = tk.update(odom, msg.ranges, msg.angle_min, msg.angle_increment,
                        msg.range_min, msg.range_max)
        if out is not None:
            publish_pose(out['pose'], out['cov_xy'], out['cov_yaw'], msg.header.stamp)

    def on_timer():
        tk = st['tracker']
        if tk is None or tk.T_mo is None:
            return
        t = TransformStamped()
        now = node.get_clock().now()
        t.header.stamp = (now + rclpy.duration.Duration(seconds=0.1)).to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = args.odom_frame
        t.transform.translation.x, t.transform.translation.y = tk.T_mo[0], tk.T_mo[1]
        t.transform.rotation.z = math.sin(tk.T_mo[2] / 2.0)
        t.transform.rotation.w = math.cos(tk.T_mo[2] / 2.0)
        bc.sendTransform(t)

    node.create_subscription(LaserScan, scan_topic, on_scan, qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped, '/initialpose', on_initial, 10)
    node.create_subscription(String, '/race/state', on_state, 10)
    node.create_timer(1.0 / max(args.rate, 1.0), on_timer)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        tk = st['tracker']
        if tk is not None:
            print('local_tracker: %s' % tk.summary(), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
