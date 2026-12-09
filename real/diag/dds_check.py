#!/usr/bin/env python3
import argparse
import os
import sys
import time

TOPICS = ('/scan', '/tf', '/odometry/filtered')
SENSOR_TOPICS = ('/scan',)
MAP_NAMES = ('exam', 'track')
GET_STATE = '/map_server/get_state'


def missing_topics(counts, min_count):
    return [name for name in TOPICS if counts.get(name, 0) < min_count]


def resolve_map_yaml(repo, names=MAP_NAMES, exists=os.path.isfile):
    for name in names:
        path = os.path.join(repo, 'real', 'race', 'maps', name, 'map.yaml')
        if exists(path):
            return path
    return None


def map_server_cmd(map_yaml, sim=False):
    cmd = ['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args',
           '-r', '__node:=map_server', '-p', 'yaml_filename:=%s' % map_yaml,
           '-p', 'topic_name:=map', '-p', 'frame_id:=map']
    if sim:
        cmd += ['-p', 'use_sim_time:=true']
    return cmd


def service_line(ok, detail, took):
    return ('%-20s %-8s %s%s'
            % (GET_STATE, 'OK' if ok else 'MISSING', detail,
               '' if took is None else ' after=%.2fs' % took))


def probe_map_server(map_yaml, seconds=25.0, sim=False, log_path=None):
    import signal
    import subprocess
    if not map_yaml:
        return False, 'no map.yaml under real/race/maps (exam/track)', None
    out = open(log_path, 'ab') if log_path else subprocess.DEVNULL
    try:
        proc = subprocess.Popen(map_server_cmd(map_yaml, sim),
                                stdout=out, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    except OSError as exc:
        return False, 'map_server did not start (%s): nav2_map_server missing?' % exc, None
    started = time.monotonic()
    try:
        import rclpy
        from lifecycle_msgs.srv import GetState
        from rclpy.node import Node
        own = not rclpy.ok()
        if own:
            rclpy.init(args=[])
        node = Node('map_server_probe')
        cli = node.create_client(GetState, GET_STATE)
        ok, detail = False, 'the service never appeared'
        deadline = time.monotonic() + seconds
        up = False
        while time.monotonic() < deadline:
            if cli.wait_for_service(timeout_sec=0.5):
                up = True
                break
            if proc.poll() is not None:
                detail = ('map_server exited with %d before the service appeared '
                          '(nav2_map_server installed? map.yaml readable?)' % proc.returncode)
                break
        if up:
            future = cli.call_async(GetState.Request())
            deadline = time.monotonic() + max(5.0, seconds / 2.0)
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if future.done() and future.result() is not None:
                ok = True
                detail = 'state=%s' % future.result().current_state.label
            else:
                detail = 'the service answered nothing'
        node.destroy_node()
        if own:
            rclpy.shutdown()
        return ok, detail, time.monotonic() - started
    finally:
        if proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(timeout=8)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    proc.wait(timeout=5)
                except Exception:
                    pass
        if out is not subprocess.DEVNULL:
            out.close()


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
    parser.add_argument('--map-server', nargs='?', const='', default=None,
                        help='also start map_server on this map.yaml and query '
                             'map_server/get_state, which is what lifecycle_manager waits for')
    parser.add_argument('--map-server-seconds', type=float, default=25.0)
    parser.add_argument('--sim', action='store_true')
    args = parser.parse_args(argv)
    repo = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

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
    service_ok = True
    if args.map_server is not None:
        map_yaml = args.map_server or resolve_map_yaml(repo)
        service_ok, detail, took = probe_map_server(
            map_yaml, seconds=args.map_server_seconds, sim=args.sim)
        print(service_line(service_ok, detail, took))
    if gone or not service_ok:
        print('FAIL: ' + ', '.join(list(gone) + ([] if service_ok else [GET_STATE])))
        return 1
    print('PASS: /scan, /tf, /odometry/filtered%s'
          % (' and ' + GET_STATE if args.map_server is not None else ' all received'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
