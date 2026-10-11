import argparse
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class Logger(Node):
    def __init__(self, out_path):
        super().__init__('cmdvel_logger')
        self.f = open(out_path, 'w')
        self.create_subscription(Twist, '/cmd_vel', self.cb, 10)
        self.t0 = time.time()

    def cb(self, msg):
        t = time.time() - self.t0
        self.f.write(f"{t:.4f},{msg.linear.x:.5f},{msg.angular.z:.5f}\n")
        self.f.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--duration', type=float, default=60.0)
    args = ap.parse_args()
    rclpy.init()
    node = Logger(args.out)
    start = time.time()
    while rclpy.ok() and (time.time() - start) < args.duration:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
