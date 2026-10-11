#!/usr/bin/env python3
import argparse
import csv
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class SpeedCal(Node):
    def __init__(self, speed, duration, out_path):
        super().__init__('speed_calibration')
        self.speed = speed
        self.duration = duration
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.out_file = open(out_path, 'w', newline='')
        self.writer = csv.writer(self.out_file)
        self.writer.writerow(['t', 'odom_linear_x', 'odom_speed_xy'])
        self.t0 = time.time()
        self.samples = []
        self.cmd_timer = self.create_timer(0.05, self.on_timer)

    def on_timer(self):
        t = time.time() - self.t0
        if t >= self.duration:
            return
        msg = Twist()
        msg.linear.x = self.speed
        self.pub.publish(msg)

    def on_odom(self, msg):
        t = time.time() - self.t0
        if t >= self.duration:
            return
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        speed_xy = (vx * vx + vy * vy) ** 0.5
        self.writer.writerow([f'{t:.4f}', f'{vx:.5f}', f'{speed_xy:.5f}'])
        self.out_file.flush()
        self.samples.append((t, vx, speed_xy))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, required=True)
    ap.add_argument('--duration', type=float, default=10.0)
    ap.add_argument('--settle', type=float, default=5.0)
    ap.add_argument('--out', required=True)
    args = ap.parse_args()

    rclpy.init()
    node = SpeedCal(args.speed, args.duration, args.out)
    start = time.time()
    while rclpy.ok() and (time.time() - start) < args.duration + 1.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    steady = [s for s in node.samples if s[0] >= args.settle]
    if steady:
        mean_vx = sum(s[1] for s in steady) / len(steady)
        mean_xy = sum(s[2] for s in steady) / len(steady)
    else:
        mean_vx = float('nan')
        mean_xy = float('nan')

    print(f'cmd_speed={args.speed}')
    print(f'steady_state_mean_odom_linear_x={mean_vx:.4f}')
    print(f'steady_state_mean_odom_speed_xy={mean_xy:.4f}')
    if args.speed != 0:
        print(f'ratio_linear_x={mean_vx / args.speed:.4f}')
        print(f'ratio_speed_xy={mean_xy / args.speed:.4f}')
    print(f'log written to {args.out}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
