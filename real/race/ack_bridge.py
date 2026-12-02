#!/usr/bin/env python3
import argparse
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REAL_DIR = os.path.dirname(HERE)
CONFIG_PATH = os.path.join(REAL_DIR, 'config', 'robot.yaml')

SPEED_EPS = 1e-6
DEFAULTS = {
    'cmd_vel': '/cmd_vel',
    'ack_cmd': '/limo/ack_cmd',
    'wheelbase_m': 0.2,
    'max_steer_rad': 0.42,
    'max_speed_mps': 1.0,
    'rate_hz': 50.0,
    'input_timeout_s': 0.3,
    'exit_zero_s': 0.6,
}


def convert(speed, yaw_rate, wheelbase=DEFAULTS['wheelbase_m'],
            max_steer=DEFAULTS['max_steer_rad'], max_speed=DEFAULTS['max_speed_mps']):
    if not (math.isfinite(speed) and math.isfinite(yaw_rate)):
        return 0.0, 0.0
    if not (math.isfinite(wheelbase) and wheelbase > 0.0
            and math.isfinite(max_steer) and max_steer > 0.0
            and math.isfinite(max_speed) and max_speed > 0.0):
        return 0.0, 0.0
    speed = max(-max_speed, min(max_speed, float(speed)))
    if abs(speed) <= SPEED_EPS:
        return 0.0, 0.0
    angle = math.atan(wheelbase * yaw_rate / abs(speed))
    angle = max(-max_steer, min(max_steer, angle))
    return speed, angle * math.copysign(1.0, speed)


class BridgeCore(object):
    def __init__(self, wheelbase=DEFAULTS['wheelbase_m'],
                 max_steer=DEFAULTS['max_steer_rad'],
                 max_speed=DEFAULTS['max_speed_mps'],
                 input_timeout_s=DEFAULTS['input_timeout_s']):
        self.wheelbase = float(wheelbase)
        self.max_steer = float(max_steer)
        self.max_speed = float(max_speed)
        self.input_timeout = float(input_timeout_s)
        self.last_input_t = None
        self.last_out = (0.0, 0.0)
        self.stale = False
        self.n_in = 0
        self.n_out = 0
        self.n_nonfinite = 0
        self.n_clamped = 0
        self.n_stale_events = 0

    def on_input(self, speed, yaw_rate, now):
        self.n_in += 1
        self.last_input_t = float(now)
        if self.stale:
            self.stale = False
        if not (math.isfinite(speed) and math.isfinite(yaw_rate)):
            self.n_nonfinite += 1
        out = convert(speed, yaw_rate, self.wheelbase, self.max_steer, self.max_speed)
        want = math.atan(self.wheelbase * yaw_rate / abs(speed)) \
            if (math.isfinite(speed) and math.isfinite(yaw_rate)
                and abs(speed) > SPEED_EPS) else 0.0
        if math.isfinite(want) and abs(want) > self.max_steer + 1e-9:
            self.n_clamped += 1
        self.last_out = out
        self.n_out += 1
        return out

    def on_timer(self, now):
        if self.last_input_t is None or float(now) - self.last_input_t > self.input_timeout:
            if not self.stale and self.last_input_t is not None:
                self.stale = True
                self.n_stale_events += 1
            elif self.last_input_t is None:
                self.stale = True
            self.last_out = (0.0, 0.0)
        self.n_out += 1
        return self.last_out

    def zero(self):
        self.last_out = (0.0, 0.0)
        self.n_out += 1
        return self.last_out

    def stats(self):
        return {'inputs': self.n_in, 'outputs': self.n_out,
                'nonfinite_inputs': self.n_nonfinite, 'steer_clamped': self.n_clamped,
                'input_timeouts': self.n_stale_events}


def load_settings(path=None, overrides=None):
    s = dict(DEFAULTS)
    path = path or CONFIG_PATH
    try:
        import yaml
        with open(path) as fh:
            cfg = yaml.safe_load(fh) or {}
    except Exception:
        cfg = {}
    topics = cfg.get('topics') or {}
    veh = cfg.get('vehicle') or {}
    lim = cfg.get('limits') or {}
    br = cfg.get('bridge') or {}
    s['cmd_vel'] = topics.get('cmd_vel', s['cmd_vel'])
    s['ack_cmd'] = topics.get('ack_cmd', s['ack_cmd'])
    s['wheelbase_m'] = float(veh.get('wheelbase_m', s['wheelbase_m']))
    s['max_steer_rad'] = float(veh.get('max_central_steer_rad', s['max_steer_rad']))
    s['max_speed_mps'] = float(lim.get('speed_max_mps', s['max_speed_mps']))
    for key in ('rate_hz', 'input_timeout_s', 'exit_zero_s'):
        s[key] = float(br.get(key, s[key]))
    for key, value in (overrides or {}).items():
        if value is not None:
            s[key] = value
    return s


def build_parser():
    ap = argparse.ArgumentParser(
        description='relay /cmd_vel Twist to the real Ackermann driver as AckermannDrive')
    ap.add_argument('--config', default=CONFIG_PATH)
    ap.add_argument('--cmd-vel')
    ap.add_argument('--ack-cmd')
    ap.add_argument('--wheelbase', type=float)
    ap.add_argument('--max-steer', type=float)
    ap.add_argument('--max-speed', type=float)
    ap.add_argument('--rate', type=float)
    ap.add_argument('--input-timeout', type=float)
    return ap


def main(argv=None):
    args = build_parser().parse_args(argv)
    s = load_settings(args.config, {
        'cmd_vel': args.cmd_vel, 'ack_cmd': args.ack_cmd,
        'wheelbase_m': args.wheelbase, 'max_steer_rad': args.max_steer,
        'max_speed_mps': args.max_speed, 'rate_hz': args.rate,
        'input_timeout_s': args.input_timeout})

    import rclpy
    import rclpy.executors
    import rclpy.signals
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    try:
        from ackermann_msgs.msg import AckermannDrive
    except ImportError:
        print('ackermann_msgs is not available in this environment.\n'
              '  next step: run this node on the robot host after '
              'source /opt/ros/humble/setup.bash and the class workspace, '
              'not inside the race container', file=sys.stderr)
        return 3

    class Bridge(Node):
        def __init__(self):
            super().__init__('twist_to_ack')
            self.core = BridgeCore(s['wheelbase_m'], s['max_steer_rad'],
                                   s['max_speed_mps'], s['input_timeout_s'])
            self.pub = self.create_publisher(AckermannDrive, s['ack_cmd'], 1)
            self.create_subscription(Twist, s['cmd_vel'], self.on_twist, 1)
            self.create_timer(1.0 / max(1.0, s['rate_hz']), self.on_timer)
            self.stale_logged = False
            self.get_logger().info(
                '%s -> %s, wheelbase %.3f m, |steer| <= %.3f rad, |speed| <= %.2f m/s, '
                '%.0f Hz, zero after %.2f s without input'
                % (s['cmd_vel'], s['ack_cmd'], s['wheelbase_m'], s['max_steer_rad'],
                   s['max_speed_mps'], s['rate_hz'], s['input_timeout_s']))

        def send(self, speed, steer):
            msg = AckermannDrive()
            msg.speed = float(speed)
            msg.steering_angle = float(steer)
            self.pub.publish(msg)

        def on_twist(self, msg):
            speed, steer = self.core.on_input(msg.linear.x, msg.angular.z, time.time())
            self.send(speed, steer)

        def on_timer(self):
            was_stale = self.core.stale
            had_input = self.core.last_input_t is not None
            speed, steer = self.core.on_timer(time.time())
            self.send(speed, steer)
            if not had_input:
                if not self.stale_logged:
                    self.stale_logged = True
                    self.get_logger().info('waiting for %s, sending speed 0'
                                           % s['cmd_vel'])
            elif self.core.stale and not was_stale:
                self.get_logger().warn('no %s for %.2f s, sending speed 0'
                                       % (s['cmd_vel'], s['input_timeout_s']))
            elif was_stale and not self.core.stale:
                self.get_logger().info('%s is back' % s['cmd_vel'])

        def stop_hard(self):
            t_end = time.time() + s['exit_zero_s']
            while time.time() < t_end:
                self.core.zero()
                self.send(0.0, 0.0)
                time.sleep(0.02)

    import signal
    rclpy.init(args=None,
               signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    stopping = {'now': False}

    def on_signal(signum, _frame):
        stopping['now'] = True
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    node = Bridge()
    try:
        while not stopping['now'] and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        try:
            if rclpy.ok():
                node.stop_hard()
            else:
                print('ROS was already shut down: no final zero command could be sent',
                      file=sys.stderr)
        except Exception as exc:
            print('could not send the final zero command: %s' % exc, file=sys.stderr)
        print('twist_to_ack stats: %s' % node.core.stats())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
