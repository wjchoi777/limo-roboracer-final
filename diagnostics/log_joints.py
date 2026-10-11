import argparse
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class Logger(Node):
    def __init__(self, out_path):
        super().__init__('joint_logger')
        self.f = open(out_path, 'w')
        self.create_subscription(JointState, '/joint_states', self.cb, 10)
        self.t0 = time.time()
        self.max_rl = 0.0
        self.max_rr = 0.0

    def cb(self, msg):
        t = time.time() - self.t0
        try:
            rl = msg.velocity[msg.name.index('rear_left_wheel_joint')]
            rr = msg.velocity[msg.name.index('rear_right_wheel_joint')]
        except ValueError:
            return
        self.max_rl = max(self.max_rl, abs(rl))
        self.max_rr = max(self.max_rr, abs(rr))
        self.f.write(f"{t:.3f},{rl:.4f},{rr:.4f},{self.max_rl:.4f},{self.max_rr:.4f}\n")
        self.f.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--duration', type=float, default=300.0)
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
