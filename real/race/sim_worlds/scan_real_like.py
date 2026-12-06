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
    out[drop_mask] = 0.0
    if blocked:
        out[blocked] = 0.0
    return out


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
            self.t_log = time.time()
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

        def on_scan(self, msg):
            drop_mask = self.rng.random(args.beams) < args.drop
            out = degrade(msg.ranges, msg.angle_min, msg.angle_increment,
                          msg.range_min, msg.range_max, want, drop_mask, blocked,
                          args.range_min, args.range_max)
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
            if args.report_every > 0 and time.time() - self.t_log > args.report_every:
                self.t_log = time.time()
                self.get_logger().info('%d frames, zero beams %.3f of the scan'
                                       % (self.frames, self.zero_sum / self.frames))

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
