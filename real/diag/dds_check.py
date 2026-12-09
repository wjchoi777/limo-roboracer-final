#!/usr/bin/env python3
import argparse
import os
import sys
import time

TOPICS = ('/scan', '/tf', '/odometry/filtered')
SENSOR_TOPICS = ('/scan',)


def missing_topics(counts, min_count):
    return [name for name in TOPICS if counts.get(name, 0) < min_count]


def transport_line(env):
    return ('rmw=%s ROS_LOCALHOST_ONLY=%s ROS_DOMAIN_ID=%s CYCLONEDDS_URI=%s FASTRTPS_DEFAULT_PROFILES_FILE=%s'
            % (env.get('RMW_IMPLEMENTATION', 'default'),
               env.get('ROS_LOCALHOST_ONLY', '0'),
               env.get('ROS_DOMAIN_ID', '0'),
               env.get('CYCLONEDDS_URI', '-'),
               env.get('FASTRTPS_DEFAULT_PROFILES_FILE', '-')))


def _build(rclpy):
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                           QoSReliabilityPolicy)
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage

    types = {'/scan': LaserScan, '/tf': TFMessage, '/odometry/filtered': Odometry}

    class DdsCheck(Node):
        def __init__(self):
            super().__init__('dds_lo_check')
            self.counts = {name: 0 for name in TOPICS}
            self.first = {name: None for name in TOPICS}
            self.started = time.monotonic()
            sensor_qos = QoSProfile(depth=5,
                                    history=QoSHistoryPolicy.KEEP_LAST,
                                    reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                    durability=QoSDurabilityPolicy.VOLATILE)
            self.subs = []
            for name in TOPICS:
                qos = sensor_qos if name in SENSOR_TOPICS else 10
                self.subs.append(self.create_subscription(
                    types[name], name, self._counter(name), qos))

        def _counter(self, name):
            def cb(_msg):
                self.counts[name] += 1
                if self.first[name] is None:
                    self.first[name] = time.monotonic() - self.started
            return cb

    return DdsCheck()


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=10.0)
    parser.add_argument('--min-count', type=int, default=5)
    args = parser.parse_args(argv)

    import rclpy
    rclpy.init(args=[])
    node = _build(rclpy)
    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    counts = dict(node.counts)
    first = dict(node.first)
    node.destroy_node()
    rclpy.shutdown()

    print(transport_line(os.environ))
    for name in TOPICS:
        got = counts.get(name, 0)
        print('%-20s %-8s count=%d first=%s'
              % (name, 'OK' if got >= args.min_count else 'MISSING', got,
                 '-' if first.get(name) is None else '%.2fs' % first[name]))
    gone = missing_topics(counts, args.min_count)
    if gone:
        print('FAIL: ' + ', '.join(gone))
        return 1
    print('PASS: /scan, /tf, /odometry/filtered all received')
    return 0


if __name__ == '__main__':
    sys.exit(main())
