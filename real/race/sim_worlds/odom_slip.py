#!/usr/bin/env python3
import argparse
import math
import sys
import time


def main(argv=None):
    ap = argparse.ArgumentParser(
        description='simulation only: republish the simulator odometry with wheel slip and '
                    'a matching odom correction transform, so the localizer sees it')
    ap.add_argument('--in-topic', default='/odom')
    ap.add_argument('--out-topic', default='/odom_slip')
    ap.add_argument('--true-frame', default='odom')
    ap.add_argument('--slip-frame', default='odom_slip')
    ap.add_argument('--base-frame', default='base_link')
    ap.add_argument('--speed-scale-pct', type=float, default=5.0)
    ap.add_argument('--yaw-scale-pct', type=float, default=5.0)
    ap.add_argument('--corner-yaw-bias-pct', type=float, default=3.0)
    ap.add_argument('--corner-rate-rads', type=float, default=0.5)
    ap.add_argument('--jitter-pct', type=float, default=1.0)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--rate', type=float, default=50.0)
    ap.add_argument('--report-every', type=float, default=10.0)
    args = ap.parse_args(argv)

    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy,
                           QoSDurabilityPolicy)
    from nav_msgs.msg import Odometry
    from tf2_ros import TransformBroadcaster
    from geometry_msgs.msg import TransformStamped

    sensor = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                        durability=QoSDurabilityPolicy.VOLATILE,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=10)

    def yaw_of(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    class Slip(Node):
        def __init__(self):
            super().__init__('odom_slip')
            self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
            rng = np.random.default_rng(args.seed)
            self.v_scale = 1.0 + float(rng.uniform(-1.0, 1.0)) * args.speed_scale_pct / 100.0
            self.w_scale = 1.0 + float(rng.uniform(-1.0, 1.0)) * args.yaw_scale_pct / 100.0
            self.rng = rng
            self.pose = None
            self.last = None
            self.true = None
            self.frames = 0
            self.corner_frames = 0
            self.t_log = time.time()
            self.pub = self.create_publisher(Odometry, args.out_topic, sensor)
            self.bc = TransformBroadcaster(self)
            self.create_subscription(Odometry, args.in_topic, self.on_odom, sensor)
            self.create_timer(1.0 / max(args.rate, 1.0), self.tick)
            self.get_logger().info(
                'odom slip: %s -> %s, speed x%.4f, yaw rate x%.4f, corner bias +%.1f %% '
                'over %.2f rad/s, jitter %.1f %%, transform %s -> %s'
                % (args.in_topic, args.out_topic, self.v_scale, self.w_scale,
                   args.corner_yaw_bias_pct, args.corner_rate_rads, args.jitter_pct,
                   args.slip_frame, args.true_frame))

        def on_odom(self, msg):
            p = msg.pose.pose.position
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.true = (float(p.x), float(p.y), yaw_of(msg.pose.pose.orientation))
            v = float(msg.twist.twist.linear.x)
            w = float(msg.twist.twist.angular.z)
            if self.pose is None:
                self.pose = list(self.true)
                self.last = (t, v, w, msg)
                return
            dt = t - self.last[0]
            self.last = (t, v, w, msg)
            if not (0.0 < dt < 0.5):
                return
            jit = args.jitter_pct / 100.0
            vs = self.v_scale * (1.0 + float(self.rng.normal(0.0, jit)))
            ws = self.w_scale * (1.0 + float(self.rng.normal(0.0, jit)))
            if abs(w) >= args.corner_rate_rads:
                ws += args.corner_yaw_bias_pct / 100.0
                self.corner_frames += 1
            vv, ww = v * vs, w * ws
            self.pose[2] += ww * dt
            self.pose[0] += vv * dt * math.cos(self.pose[2])
            self.pose[1] += vv * dt * math.sin(self.pose[2])
            self.frames += 1
            out = Odometry()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = args.slip_frame
            out.child_frame_id = msg.child_frame_id
            out.pose.pose.position.x = self.pose[0]
            out.pose.pose.position.y = self.pose[1]
            out.pose.pose.orientation.z = math.sin(self.pose[2] * 0.5)
            out.pose.pose.orientation.w = math.cos(self.pose[2] * 0.5)
            out.pose.covariance = list(msg.pose.covariance)
            out.twist.twist.linear.x = vv
            out.twist.twist.angular.z = ww
            out.twist.covariance = list(msg.twist.covariance)
            self.pub.publish(out)
            if args.report_every > 0 and time.time() - self.t_log > args.report_every:
                self.t_log = time.time()
                d = math.hypot(self.pose[0] - self.true[0], self.pose[1] - self.true[1])
                self.get_logger().info(
                    'odom slip: %d frames (%d in corners), slip pose is %.3f m and '
                    '%.4f rad from the true one'
                    % (self.frames, self.corner_frames, d,
                       math.atan2(math.sin(self.pose[2] - self.true[2]),
                                  math.cos(self.pose[2] - self.true[2]))))

        def tick(self):
            if self.pose is None or self.true is None:
                return
            dyaw = self.pose[2] - self.true[2]
            cc, ss = math.cos(dyaw), math.sin(dyaw)
            tx = self.pose[0] - (cc * self.true[0] - ss * self.true[1])
            ty = self.pose[1] - (ss * self.true[0] + cc * self.true[1])
            tr = TransformStamped()
            tr.header.stamp = self.get_clock().now().to_msg()
            tr.header.frame_id = args.slip_frame
            tr.child_frame_id = args.true_frame
            tr.transform.translation.x = tx
            tr.transform.translation.y = ty
            tr.transform.rotation.z = math.sin(dyaw * 0.5)
            tr.transform.rotation.w = math.cos(dyaw * 0.5)
            self.bc.sendTransform(tr)

    rclpy.init(args=None)
    node = Slip()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print('odom_slip: %d frames, %d in corners' % (node.frames, node.corner_frames))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
