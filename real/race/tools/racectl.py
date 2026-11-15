#!/usr/bin/env python3
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

COMMANDS = {
    'go': ('/race/go', True, 'release a standing software stop, then start the armed race node'),
    'estop': ('/race/estop', True, 'engage the software emergency stop: zero at once, disarmed'),
    'release': ('/race/estop', False, 'release the software stop; the car stays stopped until go'),
}


def main():
    ap = argparse.ArgumentParser(description='send go / estop / release to a detached race node, '
                                             'or print its state line')
    ap.add_argument('command', choices=sorted(COMMANDS) + ['status'])
    ap.add_argument('--wait', type=float, default=5.0,
                    help='seconds to wait for the race node to be subscribed/publishing')
    ap.add_argument('--repeat', type=int, default=3, help='publish the command this many times')
    args = ap.parse_args()
    rclpy.init()
    node = Node('racectl_%d' % (int(time.time() * 1000) % 100000))
    rc = 0
    try:
        if args.command == 'status':
            box = []
            node.create_subscription(String, '/race/state', lambda m: box.append(m.data), 10)
            t_end = time.time() + args.wait
            while time.time() < t_end and not box:
                rclpy.spin_once(node, timeout_sec=0.1)
            if box:
                print(box[-1])
            else:
                print('no /race/state message within %.1f s: race node not running or not reachable'
                      % args.wait)
                rc = 1
        else:
            topic, value, _ = COMMANDS[args.command]
            pub = node.create_publisher(Bool, topic, 10)
            t_end = time.time() + args.wait
            while time.time() < t_end and pub.get_subscription_count() == 0:
                rclpy.spin_once(node, timeout_sec=0.1)
            n_sub = pub.get_subscription_count()
            if n_sub == 0:
                print('no subscriber on %s within %.1f s: race node not running or not reachable'
                      % (topic, args.wait))
                rc = 1
            else:
                if args.command == 'go':
                    rel = node.create_publisher(Bool, '/race/estop', 10)
                    t_end = time.time() + args.wait
                    while time.time() < t_end and rel.get_subscription_count() == 0:
                        rclpy.spin_once(node, timeout_sec=0.1)
                    off = Bool()
                    off.data = False
                    for _ in range(max(1, args.repeat)):
                        rel.publish(off)
                        rclpy.spin_once(node, timeout_sec=0.1)
                    t_settle = time.time() + 0.3
                    while time.time() < t_settle:
                        rclpy.spin_once(node, timeout_sec=0.05)
                    print('released any standing estop before go')
                msg = Bool()
                msg.data = bool(value)
                for _ in range(max(1, args.repeat)):
                    pub.publish(msg)
                    rclpy.spin_once(node, timeout_sec=0.1)
                t_flush = time.time() + 0.5
                while time.time() < t_flush:
                    rclpy.spin_once(node, timeout_sec=0.05)
                print('sent %s -> %s data=%s (%d subscriber%s)'
                      % (args.command, topic, msg.data, n_sub, '' if n_sub == 1 else 's'))
                if args.command == 'estop':
                    print('the car holds zero and is disarmed; go releases the stop and restarts')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
