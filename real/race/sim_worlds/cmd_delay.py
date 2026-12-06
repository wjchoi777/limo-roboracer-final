#!/usr/bin/env python3
import argparse
import sys
import time


def main(argv=None):
    ap = argparse.ArgumentParser(
        description='simulation only: relay a Twist topic with a fixed transport delay')
    ap.add_argument('--in-topic', default='/cmd_vel_pre')
    ap.add_argument('--out-topic', default='/cmd_vel')
    ap.add_argument('--delay', type=float, default=0.1)
    ap.add_argument('--rate', type=float, default=100.0)
    ap.add_argument('--report-every', type=float, default=10.0)
    args = ap.parse_args(argv)

    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist

    class Delay(Node):
        def __init__(self):
            super().__init__('cmd_delay')
            self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
            self.queue = []
            self.sent = 0
            self.got = 0
            self.t_log = time.time()
            self.pub = self.create_publisher(Twist, args.out_topic, 10)
            self.create_subscription(Twist, args.in_topic, self.on_cmd, 10)
            self.create_timer(1.0 / max(args.rate, 1.0), self.tick)
            self.get_logger().info('%s -> %s delayed by %.3f s'
                                   % (args.in_topic, args.out_topic, args.delay))

        def now_s(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_cmd(self, msg):
            self.got += 1
            self.queue.append((self.now_s() + args.delay, msg))

        def tick(self):
            now = self.now_s()
            while self.queue and self.queue[0][0] <= now:
                self.pub.publish(self.queue.pop(0)[1])
                self.sent += 1
            if args.report_every > 0 and time.time() - self.t_log > args.report_every:
                self.t_log = time.time()
                self.get_logger().info('%d in, %d out, %d held'
                                       % (self.got, self.sent, len(self.queue)))

    rclpy.init(args=None)
    node = Delay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print('cmd_delay: %d in, %d out' % (node.got, node.sent))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
