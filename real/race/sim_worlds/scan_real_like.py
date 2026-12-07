#!/usr/bin/env python3
import argparse
import math
import sys
import time

import numpy as np

PROFILES = {
    'PRO': {
        'beams': 249,
        'angle_min': -1.9199,
        'angle_increment': 0.015438,
        'range_min': 0.01,
        'range_max': 64.0,
        'scan_time': 0.09984,
        'time_increment': 0.000245,
        'drop': 0.14,
        'blocked_from': 60,
        'blocked_count': 3,
    },
    'LIMO1': {
        'beams': 188,
        'angle_min': -1.570796,
        'angle_increment': 0.0167552,
        'range_min': 0.1,
        'range_max': 12.0,
        'scan_time': 0.125,
        'time_increment': 0.000333,
        'drop': 0.14,
        'blocked_from': 34,
        'blocked_count': 3,
    },
}
REAL = PROFILES['PRO']


def target_angles(beams, angle_min, increment):
    return angle_min + np.arange(beams) * increment


def pick_indices(src_angle_min, src_increment, src_n, want_angles):
    idx = np.rint((want_angles - src_angle_min) / src_increment).astype(int)
    inside = (idx >= 0) & (idx < src_n)
    idx = np.clip(idx, 0, max(src_n - 1, 0))
    return idx, inside


def degrade(src_ranges, src_angle_min, src_increment, src_range_min, src_range_max,
            want_angles, drop_mask, blocked, out_range_min, out_range_max):
    src = np.asarray(src_ranges, dtype=np.float64)
    idx, inside = pick_indices(src_angle_min, src_increment, len(src), want_angles)
    picked = src[idx]
    good = (inside & np.isfinite(picked) & (picked > src_range_min)
            & (picked < src_range_max) & (picked > out_range_min)
            & (picked < out_range_max))
    out = np.where(good, picked, 0.0)
    far = inside & (~np.isfinite(picked) | (picked >= src_range_max))
    out[drop_mask] = 0.0
    far[drop_mask] = False
    if blocked:
        out[blocked] = 0.0
        far[blocked] = False
    return out, far


def main(argv=None):
    ap = argparse.ArgumentParser(
        description='simulation only: republish /scan with the measured real-car beam '
                    'geometry, dropouts and chassis shadow')
    ap.add_argument('--in-topic', default='/scan')
    ap.add_argument('--out-topic', default='/scan_real_like')
    ap.add_argument('--profile', choices=sorted(PROFILES), default='PRO')
    ap.add_argument('--beams', type=int)
    ap.add_argument('--angle-min', type=float)
    ap.add_argument('--angle-increment', type=float)
    ap.add_argument('--range-min', type=float)
    ap.add_argument('--range-max', type=float)
    ap.add_argument('--scan-time', type=float)
    ap.add_argument('--time-increment', type=float)
    ap.add_argument('--drop', type=float)
    ap.add_argument('--blocked-from', type=int)
    ap.add_argument('--blocked-count', type=int)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--extend-map', default=None,
                    help='map yaml: beams the simulated sensor cannot reach are filled '
                         'in from the map, so the scan carries the real sensor range')
    ap.add_argument('--extend-max', type=float, default=64.0,
                    help='real sensor range in m, clipped to the map diagonal')
    ap.add_argument('--extend-step', type=float, default=0.05)
    ap.add_argument('--gt-topic', default='/odom',
                    help='ground-truth odometry used to place the simulated sensor')
    ap.add_argument('--lidar-x', type=float, default=0.1236)
    ap.add_argument('--out-frame', default=None,
                    help='frame_id to stamp the republished scan with')
    ap.add_argument('--range-noise', type=float, default=0.0,
                    help='extra gaussian range noise sigma in m on the returning beams')
    ap.add_argument('--report-every', type=float, default=10.0)
    args = ap.parse_args(argv)
    profile = PROFILES[args.profile]
    for key in ('beams', 'angle_min', 'angle_increment', 'range_min', 'range_max',
                'scan_time', 'time_increment', 'drop', 'blocked_from', 'blocked_count'):
        if getattr(args, key) is None:
            setattr(args, key, profile[key])

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy,
                           QoSDurabilityPolicy)
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry

    extend = None
    if args.extend_map:
        import math as _m
        import os as _os
        import sys as _sys
        import yaml as _yaml
        _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
        import racelib as rl
        free, _occ, _res, _origin, _ = rl.load_map(args.extend_map)
        field = rl.WallField(free, _res, _origin, max_dist=0.1)
        diag = _m.hypot(free.shape[1] * _res, free.shape[0] * _res)
        reach = min(float(args.extend_max), diag)
        T = None
        sp = _os.path.join(_os.path.dirname(_os.path.abspath(args.extend_map)),
                           'start_pose.yaml')
        if _os.path.isfile(sp):
            with open(sp) as fh:
                st = ((_yaml.safe_load(fh) or {}).get('mapping_start') or {})
            mp, od = st.get('map'), st.get('odom')
            if mp and od:
                T = rl.se2_compose([float(v) for v in mp],
                                   rl.se2_inverse([float(v) for v in od]))
        if T is None:
            raise SystemExit('scan_real_like: %s has no mapping_start pair, cannot place '
                             'the sensor for --extend-map' % sp)
        extend = {'rl': rl, 'field': field, 'reach': reach, 'T': T, 'diag': diag}

    sensor = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                        durability=QoSDurabilityPolicy.VOLATILE,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=5)
    want = target_angles(args.beams, args.angle_min, args.angle_increment)
    blocked = list(range(args.blocked_from,
                         min(args.beams, args.blocked_from + args.blocked_count)))

    class Degrader(Node):
        def __init__(self):
            super().__init__('scan_real_like')
            self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
            self.rng = np.random.default_rng(args.seed)
            self.pub = self.create_publisher(LaserScan, args.out_topic, sensor)
            self.create_subscription(LaserScan, args.in_topic, self.on_scan, sensor)
            self.frames = 0
            self.zero_sum = 0.0
            self.filled_sum = 0.0
            self.gt = None
            self.t_log = time.time()
            if extend is not None:
                self.create_subscription(Odometry, args.gt_topic, self.on_gt, sensor)
            self.get_logger().info(
                '%s: %s -> %s: %d beams, %.4f .. %.4f rad, %.6f rad/beam, '
                'range %.2f..%.1f m, %.1f Hz, drop %.2f, blocked %s, no-return as 0.0'
                % (args.profile, args.in_topic, args.out_topic, args.beams,
                   want[0], want[-1], args.angle_increment, args.range_min,
                   args.range_max, 1.0 / max(args.scan_time, 1e-6), args.drop,
                   blocked or 'none'))
            if args.range_noise > 0.0:
                self.get_logger().info('extra range noise sigma %.3f m'
                                       % args.range_noise)
            if extend is not None:
                self.get_logger().info(
                    'unreachable beams filled from %s out to %.2f m (map diagonal '
                    '%.2f m), sensor placed from %s'
                    % (args.extend_map, extend['reach'], extend['diag'], args.gt_topic))

        def on_gt(self, msg):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.gt = [float(p.x), float(p.y), float(yaw)]

        def fill_far(self, out, far):
            if extend is None or self.gt is None or not far.any():
                return out, 0
            rl = extend['rl']
            pose = rl.se2_compose(extend['T'], self.gt)
            ox = pose[0] + math.cos(pose[2]) * args.lidar_x
            oy = pose[1] + math.sin(pose[2]) * args.lidar_x
            idx = np.flatnonzero(far)
            d = rl.map_ray_lengths(extend['field'], ox, oy, pose[2] + want[idx],
                                   extend['reach'], step=args.extend_step)
            keep = (d > args.range_min) & (d < args.range_max)
            out[idx[keep]] = d[keep]
            return out, int(keep.sum())

        def on_scan(self, msg):
            drop_mask = self.rng.random(args.beams) < args.drop
            out, far = degrade(msg.ranges, msg.angle_min, msg.angle_increment,
                               msg.range_min, msg.range_max, want, drop_mask, blocked,
                               args.range_min, args.range_max)
            out, n_filled = self.fill_far(out, far)
            if args.range_noise > 0.0:
                live = out > args.range_min
                out = np.where(live, np.maximum(
                    out + self.rng.normal(0.0, args.range_noise, args.beams),
                    args.range_min + 1e-6), out)
            new = LaserScan()
            new.header = msg.header
            if args.out_frame:
                new.header.frame_id = args.out_frame
            new.angle_min = float(want[0])
            new.angle_max = float(want[-1])
            new.angle_increment = float(args.angle_increment)
            new.time_increment = float(args.time_increment)
            new.scan_time = float(args.scan_time)
            new.range_min = float(args.range_min)
            new.range_max = float(args.range_max)
            new.ranges = [float(v) for v in out]
            self.pub.publish(new)
            self.frames += 1
            self.zero_sum += float(np.mean(out <= args.range_min))
            self.filled_sum += n_filled
            if args.report_every > 0 and time.time() - self.t_log > args.report_every:
                self.t_log = time.time()
                self.get_logger().info(
                    '%d frames, zero beams %.3f of the scan%s'
                    % (self.frames, self.zero_sum / self.frames,
                       '' if extend is None else
                       ', %.1f beams/frame filled from the map'
                       % (self.filled_sum / self.frames)))

    rclpy.init(args=None)
    node = Degrader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.frames:
            print('scan_real_like: %d frames, mean zero-beam fraction %.3f'
                  % (node.frames, node.zero_sum / node.frames))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
