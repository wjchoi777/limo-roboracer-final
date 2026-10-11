#!/usr/bin/env python3
import argparse
import csv
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState


class DirectTest(Node):
    def __init__(self, topic, speed, steer, duration, rate, out_path, threshold):
        super().__init__('ackermann_direct_test')
        self.speed = speed
        self.steer = steer
        self.duration = duration
        self.threshold = threshold
        self.pub = self.create_publisher(Twist, topic, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint, 10)
        self.out_file = open(out_path, 'w', newline='')
        self.writer = csv.writer(self.out_file)
        self.writer.writerow(['t', 'rear_left_vel', 'rear_right_vel'])
        self.t0 = time.time()
        self.divergence_time = None
        self.max_rl = 0.0
        self.max_rr = 0.0
        self.timer = self.create_timer(1.0 / rate, self.on_timer)

    def on_timer(self):
        t = time.time() - self.t0
        if t >= self.duration or self.divergence_time is not None:
            return
        msg = Twist()
        msg.linear.x = self.speed
        msg.angular.z = self.steer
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
    ap.add_argument('--topic', default='/ackermann_controller/cmd_vel')
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--steer', type=float, default=0.15)
    ap.add_argument('--duration', type=float, default=25.0)
    ap.add_argument('--rate', type=float, default=20.0)
    ap.add_argument('--threshold', type=float, default=50.0)
    ap.add_argument('--out', default='ackermann_direct_test.csv')
    args = ap.parse_args()

    rclpy.init()
    node = DirectTest(args.topic, args.speed, args.steer, args.duration, args.rate, args.out, args.threshold)
    start = time.time()
    try:
        while rclpy.ok() and (time.time() - start) < args.duration + 2.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.divergence_time is not None:
                break
    except KeyboardInterrupt:
        pass

    print(f'topic={args.topic} speed={args.speed} steer={args.steer} duration={args.duration}')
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
