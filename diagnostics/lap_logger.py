import argparse
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class LapLogger(Node):
    def __init__(self, out_path):
        super().__init__('lap_logger')
        self.f = open(out_path, 'w')
        self.create_subscription(Odometry, '/odom', self.cb, 10)
        self.t0 = time.time()

    def cb(self, msg):
        t = time.time() - self.t0
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.f.write(f"{t:.3f},{x:.4f},{y:.4f}\n")
        self.f.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--duration', type=float, default=300.0)
    args = ap.parse_args()
    rclpy.init()
    node = LapLogger(args.out)
    start = time.time()
    while rclpy.ok() and (time.time() - start) < args.duration:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
