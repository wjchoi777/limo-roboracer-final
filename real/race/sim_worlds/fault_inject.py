#!/usr/bin/env python3
"""Simulator-side error injection. Reads the clean Gazebo outputs on the _raw
topics and republishes degraded copies on the topics the stack listens to.

Nothing in real/race or real/config is touched: the robot model copy used by
stress_sim.launch.py sends the plugin output to /scan_raw, /odom_raw and
/tf_raw, and the twist adapter listens on /cmd_vel_delayed.
"""
import argparse
import json
import math
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage

SENSOR = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT,
                    history=QoSHistoryPolicy.KEEP_LAST)
TF_QOS = QoSProfile(depth=100, reliability=QoSReliabilityPolicy.RELIABLE,
                    history=QoSHistoryPolicy.KEEP_LAST)

DEFAULTS = {
    'scan': {'range_stddev_m': 0.0, 'range_bias_m': 0.0, 'dropout_frac': 0.0,
             'sector_dropout_deg': 0.0, 'rate_hz': 0.0, 'drop_every_n': 0.0,
             'onset_s': 0.0},
    'odom': {'slip': 0.0, 'yaw_scale_err': 0.0, 'yaw_bias_rad_per_m': 0.0,
             'xy_walk_stddev_m': 0.0, 'yaw_walk_stddev_rad': 0.0, 'onset_s': 0.0},
    'cmd': {'delay_s': 0.0, 'jitter_s': 0.0},
}


def merged(cfg):
    out = {k: dict(v) for k, v in DEFAULTS.items()}
    for group, values in (cfg or {}).items():
        if group.startswith('_'):
            continue
        if group not in out:
            raise SystemExit('unknown fault group: %s' % group)
        for key, value in (values or {}).items():
            if key not in out[group]:
                raise SystemExit('unknown fault key: %s.%s' % (group, key))
            out[group][key] = float(value)
    return out


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def set_yaw(q, yaw):
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class FaultInjector(Node):
    def __init__(self, cfg, seed):
        super().__init__('fault_inject')
        self.cfg = cfg
        self.rng = random.Random(seed)
        self.t0 = None
        self.scan_last = None
        self.true_prev = None
        self.fault_pose = None
        self.dropped_scans = 0
        self.scans_in = 0
        self.scan_seq = 0
        self.beams_dropped = 0
        self.beams_total = 0
        self.cmd_queue = []
        self.drift_m = 0.0
        self.drift_rad = 0.0

        self.scan_pub = self.create_publisher(LaserScan, '/scan', SENSOR)
        self.odom_pub = self.create_publisher(Odometry, '/odom', SENSOR)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', TF_QOS)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_delayed', 10)

        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, SENSOR)
        self.create_subscription(Odometry, '/odom_raw', self.on_odom, SENSOR)
        self.create_subscription(TFMessage, '/tf_raw', self.on_tf, TF_QOS)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(0.005, self.pump_cmd)
        self.create_timer(10.0, self.report)
        self.get_logger().info('fault_inject up: %s' % json.dumps(cfg))

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self):
        t = self.now_s()
        if self.t0 is None:
            self.t0 = t
        return t - self.t0

    def active(self, group):
        return self.elapsed() >= self.cfg[group]['onset_s']

    def on_scan(self, msg):
        self.scans_in += 1
        c = self.cfg['scan']
        if self.active('scan') and c['drop_every_n'] >= 2.0:
            # Decimating an 8 Hz stream can only divide it, so the honest knob
            # is "drop one scan in every n" (n=3 -> 5.33 Hz, n=2 -> 4 Hz).
            self.scan_seq += 1
            if self.scan_seq % int(c['drop_every_n']) == 0:
                self.dropped_scans += 1
                return
        if self.active('scan') and c['rate_hz'] > 0.0:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.scan_last is not None and stamp - self.scan_last < 1.0 / c['rate_hz'] - 1e-4:
                self.dropped_scans += 1
                return
            self.scan_last = stamp
        if not self.active('scan'):
            self.scan_pub.publish(msg)
            return
        ranges = list(msg.ranges)
        n = len(ranges)
        self.beams_total += n
        sector = 0
        if c['sector_dropout_deg'] > 0.0 and msg.angle_increment > 0.0:
            width = int(c['sector_dropout_deg'] * math.pi / 180.0 / msg.angle_increment)
            start = self.rng.randrange(n) if n else 0
            for k in range(width):
                ranges[(start + k) % n] = float('inf')
            sector = width
        for i in range(n):
            r = ranges[i]
            if not math.isfinite(r):
                continue
            if c['dropout_frac'] > 0.0 and self.rng.random() < c['dropout_frac']:
                ranges[i] = float('inf')
                self.beams_dropped += 1
                continue
            if c['range_stddev_m'] > 0.0 or c['range_bias_m'] != 0.0:
                r = r + c['range_bias_m'] + self.rng.gauss(0.0, c['range_stddev_m'])
                ranges[i] = max(msg.range_min, min(msg.range_max, r))
        self.beams_dropped += sector
        msg.ranges = ranges
        self.scan_pub.publish(msg)

    def faulted(self, x, y, yaw):
        """Accumulate the faulted dead-reckoning pose from the true increment."""
        c = self.cfg['odom']
        if self.true_prev is None or not self.active('odom'):
            self.true_prev = (x, y, yaw)
            if self.fault_pose is None or not self.active('odom'):
                self.fault_pose = (x, y, yaw)
            return self.fault_pose
        px, py, pyaw = self.true_prev
        dx, dy = x - px, y - py
        dyaw = wrap(yaw - pyaw)
        heading = pyaw + 0.5 * dyaw
        ds = dx * math.cos(heading) + dy * math.sin(heading)
        dn = -dx * math.sin(heading) + dy * math.cos(heading)
        self.true_prev = (x, y, yaw)
        ds_f = ds * (1.0 + c['slip'])
        dyaw_f = dyaw * (1.0 + c['yaw_scale_err']) + c['yaw_bias_rad_per_m'] * ds
        if c['xy_walk_stddev_m'] > 0.0:
            ds_f += self.rng.gauss(0.0, c['xy_walk_stddev_m'])
        if c['yaw_walk_stddev_rad'] > 0.0:
            dyaw_f += self.rng.gauss(0.0, c['yaw_walk_stddev_rad'])
        fx, fy, fyaw = self.fault_pose
        h = fyaw + 0.5 * dyaw_f
        fx += ds_f * math.cos(h) - dn * math.sin(h)
        fy += ds_f * math.sin(h) + dn * math.cos(h)
        fyaw = wrap(fyaw + dyaw_f)
        self.fault_pose = (fx, fy, fyaw)
        self.drift_m = math.hypot(fx - x, fy - y)
        self.drift_rad = abs(wrap(fyaw - yaw))
        return self.fault_pose

    def on_tf(self, msg):
        out = TFMessage()
        for tr in msg.transforms:
            if tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_link':
                x, y, yaw = self.faulted(tr.transform.translation.x,
                                         tr.transform.translation.y,
                                         yaw_of(tr.transform.rotation))
                tr.transform.translation.x = x
                tr.transform.translation.y = y
                set_yaw(tr.transform.rotation, yaw)
            out.transforms.append(tr)
        self.tf_pub.publish(out)

    def on_odom(self, msg):
        c = self.cfg['odom']
        if self.active('odom') and self.fault_pose is not None:
            x, y, yaw = self.fault_pose
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = y
            set_yaw(msg.pose.pose.orientation, yaw)
            msg.twist.twist.linear.x *= (1.0 + c['slip'])
            msg.twist.twist.angular.z *= (1.0 + c['yaw_scale_err'])
        self.odom_pub.publish(msg)

    def on_cmd(self, msg):
        c = self.cfg['cmd']
        delay = c['delay_s']
        if c['jitter_s'] > 0.0:
            delay += abs(self.rng.gauss(0.0, c['jitter_s']))
        if delay <= 0.0:
            self.cmd_pub.publish(msg)
            return
        self.cmd_queue.append((self.now_s() + delay, msg))

    def pump_cmd(self):
        if not self.cmd_queue:
            return
        now = self.now_s()
        while self.cmd_queue and self.cmd_queue[0][0] <= now:
            self.cmd_pub.publish(self.cmd_queue.pop(0)[1])

    def report(self):
        self.get_logger().info(
            'injector t=%.1f scans=%d dropped=%d beams_dropped=%d drift=%.3f m %.2f deg'
            % (self.elapsed(), self.scans_in, self.dropped_scans, self.beams_dropped,
               self.drift_m, math.degrees(self.drift_rad)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default='')
    ap.add_argument('--seed', type=int, default=7)
    args, _ = ap.parse_known_args()
    cfg = {}
    if args.config:
        with open(args.config) as fh:
            cfg = json.load(fh)
    rclpy.init()
    node = FaultInjector(merged(cfg), args.seed)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
