#!/usr/bin/env python3
import argparse
import csv
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry


class Intervention(Node):
    def __init__(self, args):
        super().__init__('divergence_intervention')
        self.args = args
        self.pub = self.create_publisher(Twist, args.topic, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.out_file = open(args.out, 'w', newline='')
        self.writer = csv.writer(self.out_file)
        self.writer.writerow(['t', 'phase', 'rear_left', 'rear_right', 'x', 'y'])

        self.t0 = time.time()
        self.x = None
        self.y = None
        self.x0 = None
        self.y0 = None
        self.last_rl = 0.0
        self.last_rr = 0.0

        self.baseline_samples = []
        self.v_normal = None
        self.phase = 'baseline'
        self.phase_start_t = 0.0
        self.t_trigger = None
        self.t_full_divergence = None
        self.t_redivergence_from_resume = None
        self.redivergence_trigger_seen = None
        self.done = False

        self.cmd_speed = args.speed
        self.cmd_steer = args.steer

        self.timer = self.create_timer(1.0 / 20.0, self.on_timer)

    def on_odom(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        if self.x0 is None:
            self.x0, self.y0 = self.x, self.y

    def on_timer(self):
        if self.done:
            return
        msg = Twist()
        msg.linear.x = self.cmd_speed
        msg.angular.z = self.cmd_steer
        self.pub.publish(msg)

    def dist_traveled(self):
        if self.x is None or self.x0 is None:
            return 0.0
        return math.hypot(self.x - self.x0, self.y - self.y0)

    def on_joint(self, msg):
        t = time.time() - self.t0
        try:
            rl = msg.velocity[msg.name.index('rear_left_wheel_joint')]
            rr = msg.velocity[msg.name.index('rear_right_wheel_joint')]
        except ValueError:
            return
        self.last_rl, self.last_rr = rl, rr
        self.writer.writerow([f'{t:.4f}', self.phase, f'{rl:.5f}', f'{rr:.5f}',
                               f'{self.x}', f'{self.y}'])
        self.out_file.flush()

        if t > self.args.max_duration:
            self.done = True
            self.cmd_speed, self.cmd_steer = 0.0, 0.0
            return

        if self.phase == 'baseline':
            self.baseline_samples.append(abs(rl))
            if t >= self.args.baseline_time:
                self.v_normal = sum(self.baseline_samples) / len(self.baseline_samples)
                self.get_logger().info(f'v_normal={self.v_normal:.3f}')
                self.phase = 'driving_pre'
                self.phase_start_t = t
                self.cmd_speed, self.cmd_steer = self.args.speed, self.args.steer

        elif self.phase == 'driving_pre':
            if abs(rl) >= self.args.trigger_ratio * max(self.v_normal, 0.05):
                self.t_trigger = t
                self.get_logger().info(f't_trigger={t:.3f} rl={rl:.3f} dist={self.dist_traveled():.3f}')
                if self.args.intervention == 'none':
                    self.phase = 'driving_post'
                    self.phase_start_t = t
                else:
                    self.phase = 'intervention'
                    self.phase_start_t = t
                    if self.args.intervention == 'stop':
                        self.cmd_speed, self.cmd_steer = 0.0, 0.0
                    elif self.args.intervention == 'straight':
                        self.cmd_speed, self.cmd_steer = self.args.speed, 0.0
                    elif self.args.intervention == 'reverse_steer':
                        self.cmd_speed, self.cmd_steer = self.args.speed, -self.args.steer
            if abs(rl) >= 50.0:
                self.t_full_divergence = t
                self.get_logger().info(f'FULL_DIVERGENCE t={t:.3f} dist={self.dist_traveled():.3f}')
                self.done = True
                self.cmd_speed, self.cmd_steer = 0.0, 0.0

        elif self.phase == 'intervention':
            if t - self.phase_start_t >= self.args.intervention_duration:
                self.phase = 'driving_post'
                self.phase_start_t = t
                self.cmd_speed, self.cmd_steer = self.args.speed, self.args.steer
                self.get_logger().info(f'RESUME at t={t:.3f}')

        elif self.phase == 'driving_post':
            since_resume = t - self.phase_start_t
            if self.redivergence_trigger_seen is None and abs(rl) >= self.args.trigger_ratio * max(self.v_normal, 0.05):
                self.redivergence_trigger_seen = since_resume
                self.get_logger().info(f'post_trigger_again_after={since_resume:.3f}')
            if abs(rl) >= 50.0:
                self.t_redivergence_from_resume = since_resume
                self.get_logger().info(f'FULL_DIVERGENCE_AFTER_RESUME={since_resume:.3f} '
                                        f'(abs t={t:.3f}) dist={self.dist_traveled():.3f}')
                self.done = True
                self.cmd_speed, self.cmd_steer = 0.0, 0.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/cmd_vel')
    ap.add_argument('--speed', type=float, required=True)
    ap.add_argument('--steer', type=float, required=True)
    ap.add_argument('--baseline-time', type=float, default=1.0)
    ap.add_argument('--trigger-ratio', type=float, default=2.0)
    ap.add_argument('--intervention', choices=['none', 'stop', 'straight', 'reverse_steer'], default='none')
    ap.add_argument('--intervention-duration', type=float, default=0.0)
    ap.add_argument('--max-duration', type=float, default=60.0)
    ap.add_argument('--out', required=True)
    args = ap.parse_args()

    rclpy.init()
    node = Intervention(args)
    start = time.time()
    try:
        while rclpy.ok() and not node.done and (time.time() - start) < args.max_duration + 3.0:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass

    print(f'v_normal={node.v_normal}')
    print(f't_trigger={node.t_trigger}')
    print(f't_full_divergence(pre-intervention, if no intervention)={node.t_full_divergence}')
    print(f'redivergence_trigger_seen_after_resume={node.redivergence_trigger_seen}')
    print(f't_redivergence_from_resume={node.t_redivergence_from_resume}')
    print(f'dist_traveled_total={node.dist_traveled()}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
