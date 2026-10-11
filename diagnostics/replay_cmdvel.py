#!/usr/bin/env python3
import argparse
import csv
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState


class Replay(Node):
    def __init__(self, csv_path, topic, duration, out_path, threshold):
        super().__init__('replay_cmdvel')
        self.rows = []
        with open(csv_path) as f:
            for line in f:
                t, lx, az = line.strip().split(',')
                t = float(t)
                if t > duration:
                    break
                self.rows.append((t, float(lx), float(az)))
        self.pub = self.create_publisher(Twist, topic, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint, 10)
        self.out_file = open(out_path, 'w', newline='')
        self.writer = csv.writer(self.out_file)
        self.writer.writerow(['t', 'rear_left_vel', 'rear_right_vel'])
        self.t0 = time.time()
        self.idx = 0
        self.divergence_time = None
        self.max_rl = 0.0
        self.max_rr = 0.0
        self.duration = duration
        self.threshold = threshold
        self.timer = self.create_timer(0.02, self.on_timer)

    def on_timer(self):
        t = time.time() - self.t0
        if t >= self.duration or self.divergence_time is not None:
            return
        while self.idx < len(self.rows) - 1 and self.rows[self.idx + 1][0] <= t:
            self.idx += 1
        _, lx, az = self.rows[self.idx]
        msg = Twist()
        msg.linear.x = lx
        msg.angular.z = az
        self.pub.publish(msg)

    def on_joint(self, msg):
        t = time.time() - self.t0
        if t >= self.duration or self.divergence_time is not None:
            return
        try:
            rl = msg.velocity[msg.name.index('rear_left_wheel_joint')]
            rr = msg.velocity[msg.name.index('rear_right_wheel_joint')]
        except ValueError:
            return
        self.max_rl = max(self.max_rl, abs(rl))
        self.max_rr = max(self.max_rr, abs(rr))
        self.writer.writerow([f'{t:.4f}', f'{rl:.5f}', f'{rr:.5f}'])
        self.out_file.flush()
        if abs(rl) >= self.threshold or abs(rr) >= self.threshold:
            self.divergence_time = t
            which = 'rear_left' if abs(rl) >= self.threshold else 'rear_right'
            self.get_logger().info(f'DIVERGED at t={t:.2f}s on {which} (rl={rl:.2f} rr={rr:.2f})')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv', required=True)
    ap.add_argument('--topic', default='/cmd_vel')
    ap.add_argument('--duration', type=float, default=25.0)
    ap.add_argument('--threshold', type=float, default=50.0)
    ap.add_argument('--out', default='replay_result.csv')
    args = ap.parse_args()

    rclpy.init()
    node = Replay(args.csv, args.topic, args.duration, args.out, args.threshold)
    start = time.time()
    try:
        while rclpy.ok() and (time.time() - start) < args.duration + 2.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.divergence_time is not None:
                break
    except KeyboardInterrupt:
        pass

    print(f'replayed {args.csv} on {args.topic} for up to {args.duration}s')
    print(f'max |rear_left|={node.max_rl:.2f} rad/s  max |rear_right|={node.max_rr:.2f} rad/s')
    if node.divergence_time is not None:
        print(f'DIVERGED at t={node.divergence_time:.2f}s (threshold={args.threshold} rad/s)')
    else:
        print(f'no divergence above {args.threshold} rad/s observed within {args.duration}s')
    print(f'log written to {args.out}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
