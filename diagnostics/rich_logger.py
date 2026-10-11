import argparse
import math
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState


def quat_to_rpy(q):
    sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2 * (q.w * q.y - q.z * q.x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)
    siny_cosp = 2 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class Logger(Node):
    def __init__(self, out_path):
        super().__init__('rich_logger')
        self.f = open(out_path, 'w')
        self.f.write('t,x,y,z,roll,pitch,yaw,vx,vy,vz,rear_left,rear_right\n')
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint, 10)
        self.t0 = time.time()
        self.last_odom = None
        self.last_joint = (0.0, 0.0)

    def on_joint(self, msg):
        try:
            rl = msg.velocity[msg.name.index('rear_left_wheel_joint')]
            rr = msg.velocity[msg.name.index('rear_right_wheel_joint')]
            self.last_joint = (rl, rr)
        except ValueError:
            pass

    def on_odom(self, msg):
        t = time.time() - self.t0
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        roll, pitch, yaw = quat_to_rpy(q)
        v = msg.twist.twist.linear
        rl, rr = self.last_joint
        self.f.write(f"{t:.4f},{p.x:.5f},{p.y:.5f},{p.z:.5f},{roll:.5f},{pitch:.5f},{yaw:.5f},"
                     f"{v.x:.5f},{v.y:.5f},{v.z:.5f},{rl:.4f},{rr:.4f}\n")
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
