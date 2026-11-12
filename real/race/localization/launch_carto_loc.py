#!/usr/bin/env python3
import json
import math
import os
import signal
import subprocess
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
sys.path.insert(0, RACE)
sys.path.insert(0, os.path.join(os.path.dirname(RACE), 'diag'))
import diaglib
import racelib as rl

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException

MAPS_DIR = os.path.join(RACE, 'maps')
CONFIG_DIR = os.path.join(RACE, 'config')
SENSOR = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                    durability=QoSDurabilityPolicy.VOLATILE,
                    history=QoSHistoryPolicy.KEEP_LAST, depth=20)


def spawn(args, log_path):
    fh = open(log_path, 'ab')
    return subprocess.Popen(args, stdout=fh, stderr=subprocess.STDOUT,
                            preexec_fn=os.setsid), fh


def stop(pf):
    proc, fh = pf
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=8)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                proc.wait(timeout=5)
            except Exception:
                pass
    try:
        fh.close()
    except Exception:
        pass


class LocCheck(Node):
    def __init__(self, use_sim_time):
        super().__init__('carto_loc_check')
        if use_sim_time:
            self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.odom_tf_last = None
        self.odom_tf_anomalies = 0
        self.odom_tf_count = 0
        self.create_subscription(TFMessage, '/tf', self.on_tf, SENSOR)

    def on_tf(self, msg):
        for tr in msg.transforms:
            if tr.header.frame_id.lstrip('/') == 'odom' and tr.child_frame_id.lstrip('/') == 'base_link':
                stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
                self.odom_tf_count += 1
                if self.odom_tf_last is not None and stamp <= self.odom_tf_last - 1e-9:
                    self.odom_tf_anomalies += 1
                self.odom_tf_last = stamp

    def map_tf_age(self):
        try:
            tr = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None, None
        t = tr.transform.translation
        pose = [float(t.x), float(t.y), float(rl.yaw_from_quat(tr.transform.rotation))]
        stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        return pose, max(0.0, now - stamp)


def main():
    ap = diaglib.base_parser('Cartographer pure localization against a saved pbstream')
    ap.add_argument('--loc', choices=['amcl', 'carto'], default='carto',
                    help='hand over to launch_amcl.py when amcl is chosen')
    ap.add_argument('--map-name', default='track_real', help='map directory under real/race/maps')
    ap.add_argument('--pbstream', default=None, help='pbstream instead of the --map-name default')
    ap.add_argument('--odom-topic', default=None, help='odometry topic for Cartographer')
    ap.add_argument('--initial-pose', default=None,
                    help='x,y,yaw in the map frame; default from start_pose.yaml')
    ap.add_argument('--hold', action='store_true', help='keep running until Ctrl+C')
    ap.add_argument('--settle', type=float, default=30.0,
                    help='seconds to wait for map -> base_link (default 30)')
    args = ap.parse_args()
    if args.loc == 'amcl':
        cmd = [sys.executable, os.path.join(HERE, 'launch_amcl.py')]
        for k in ('model', 'config', 'logdir'):
            v = getattr(args, k)
            if v:
                cmd += ['--' + k, str(v)]
        if args.sim:
            cmd += ['--sim']
        if args.hold:
            cmd += ['--hold']
        cmd += ['--map-name', args.map_name]
        return subprocess.call(cmd)

    if args.timeout is None:
        args.timeout = 600.0
    session = diaglib.Session(args, 'launch_carto_loc')
    cfg = session.cfg
    topics = cfg.get('topics', {})
    map_dir = os.path.join(MAPS_DIR, args.map_name)
    pbstream = args.pbstream or os.path.join(map_dir, 'map.pbstream')
    map_yaml = os.path.join(map_dir, 'map.yaml')
    if not os.path.isfile(pbstream):
        print('no pbstream at %s - mapping_real.py writes it with write_state' % pbstream)
        return 2

    sim = ['-p', 'use_sim_time:=true'] if session.sim else []
    log = session.path('carto_loc.log')
    scan_topic = topics.get('scan', '/scan')

    diaglib.interrupt_on_signals()
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    probe = rclpy.create_node('carto_loc_probe')
    if session.sim:
        probe.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    t_end = time.time() + 4.0
    while time.time() < t_end:
        rclpy.spin_once(probe, timeout_sec=0.2)
    odom_topic = args.odom_topic
    if odom_topic is None:
        want = topics.get('odom_filtered', '/odom/filtered')
        found = diaglib.find_topic_of_type(probe, 'nav_msgs/msg/Odometry', (want,))
        odom_topic = found or topics.get('odom', '/odom')
        if odom_topic != want:
            print('%s is not published, Cartographer will use %s' % (want, odom_topic))
    probe.destroy_node()

    pose = None
    pose_src = 'none'
    if args.initial_pose:
        pose = [float(x) for x in args.initial_pose.split(',')][:3]
        pose_src = 'command line'
    else:
        sp = os.path.join(map_dir, 'start_pose.yaml')
        if os.path.isfile(sp):
            with open(sp) as fh:
                d = yaml.safe_load(fh) or {}
            p = d.get('race_initial')
            if p and len(p) >= 3:
                pose = [float(p[0]), float(p[1]), float(p[2])]
                pose_src = sp
    print('pbstream %s' % pbstream)
    if pose:
        print('initial pose (%.3f, %.3f, %.3f rad) from %s, passed to start_trajectory'
              % (pose[0], pose[1], pose[2], pose_src))
    else:
        print('no initial pose available, Cartographer will localize globally')

    procs = []
    try:
        procs.append(spawn(['ros2', 'run', 'cartographer_ros', 'cartographer_node',
                            '-configuration_directory', CONFIG_DIR,
                            '-configuration_basename', 'limo_2d_loc.lua',
                            '-load_state_filename', pbstream,
                            '-load_frozen_state', 'true',
                            '--ros-args', '--log-level', 'warn',
                            '-r', 'scan:=%s' % scan_topic,
                            '-r', 'odom:=%s' % odom_topic] + sim, log))
        if os.path.isfile(map_yaml):
            procs.append(spawn(['ros2', 'run', 'nav2_map_server', 'map_server',
                                '--ros-args', '-r', '__node:=map_server',
                                '-p', 'yaml_filename:=%s' % map_yaml,
                                '-p', 'topic_name:=map', '-p', 'frame_id:=map'] + sim, log))
            time.sleep(1.5)
            procs.append(spawn(['ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager',
                                '--ros-args', '-r', '__node:=lifecycle_manager_carto_map',
                                '-p', 'autostart:=true',
                                '-p', "node_names:=['map_server']",
                                '-p', 'bond_timeout:=0.0'] + sim, log))
        time.sleep(4.0)

        if pose:
            payload = ("{configuration_directory: '%s', configuration_basename: 'limo_2d_loc.lua', "
                       "use_initial_pose: true, initial_pose: {position: {x: %.6f, y: %.6f, z: 0.0}, "
                       "orientation: {x: 0.0, y: 0.0, z: %.9f, w: %.9f}}, relative_to_trajectory_id: 0}"
                       % (CONFIG_DIR, pose[0], pose[1],
                          math.sin(pose[2] / 2.0), math.cos(pose[2] / 2.0)))
            r = subprocess.run(['ros2', 'service', 'call', '/start_trajectory',
                                'cartographer_ros_msgs/srv/StartTrajectory', payload],
                               capture_output=True, text=True, timeout=60)
            ok = r.returncode == 0 and 'status' in (r.stdout or '')
            print('start_trajectory with the initial pose: %s' % ('ok' if ok else 'see the log'))
            if not ok:
                print((r.stdout or '')[-300:] + (r.stderr or '')[-300:])

        node = LocCheck(session.sim)
        got = None
        age = None
        t0 = time.time()
        while time.time() - t0 < args.settle:
            rclpy.spin_once(node, timeout_sec=0.1)
            got, age = node.map_tf_age()
            if got is not None:
                break
            if session.expired():
                break
        report = {
            'model': session.model, 'hostname': session.host, 'config': session.cfg_path,
            'date': time.strftime('%Y-%m-%dT%H:%M:%S'), 'sim': session.sim, 'loc': 'carto',
            'pbstream': pbstream, 'map_name': args.map_name, 'scan_topic': scan_topic,
            'odom_topic': odom_topic, 'initial_pose': pose, 'initial_pose_source': pose_src,
            'settle_s': time.time() - t0,
        }
        if got is None:
            print('FAILED: map -> base_link never appeared within %.0f s' % args.settle)
            print('  check %s' % log)
            report['ok'] = False
            report['why'] = 'no map -> base_link transform'
        else:
            print('map -> base_link available: (%.3f, %.3f, %.3f rad), transform age %.3f s'
                  % (got[0], got[1], got[2], age))
            report['ok'] = True
            report['pose'] = got
            report['tf_age_s'] = age
            if pose:
                report['initial_pose_error_m'] = math.hypot(got[0] - pose[0], got[1] - pose[1])
        t1 = time.time()
        while time.time() - t1 < 3.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        report['odom_tf_count'] = node.odom_tf_count
        report['odom_tf_stamp_regressions'] = node.odom_tf_anomalies
        if node.odom_tf_anomalies:
            print('WARNING: odom -> base_link showed %d stamp regressions in 3 s'
                  % node.odom_tf_anomalies)
        else:
            print('odom -> base_link: %d messages, no stamp regression' % node.odom_tf_count)

        with open(session.path('launch_carto_loc.json'), 'w') as fh:
            json.dump(report, fh, indent=2, default=str)
        f = diaglib.fmt
        L = ['# launch_carto_loc - %s @ %s' % (report['model'], report['hostname']), '',
             '- date: %s' % report['date'],
             '- config: `%s`' % report['config'],
             '- sim: %s, pbstream `%s`' % (report['sim'], report['pbstream']),
             '- scan `%s`, odom `%s`' % (report['scan_topic'], report['odom_topic']),
             '- initial pose: %s (%s)' % (report['initial_pose'], report['initial_pose_source']),
             '- bring-up: **%s**' % ('ok' if report.get('ok') else 'FAILED - ' + str(report.get('why'))),
             '']
        if report.get('ok'):
            L.append('- map -> base_link at (%s, %s, %s rad), transform age %s s'
                     % (f(report['pose'][0]), f(report['pose'][1]), f(report['pose'][2]),
                        f(report.get('tf_age_s'))))
            if 'initial_pose_error_m' in report:
                L.append('- %s m from the requested initial pose'
                         % f(report['initial_pose_error_m']))
        L.append('- odom -> base_link: %s messages in 3 s, %s stamp regressions'
                 % (report.get('odom_tf_count'), report.get('odom_tf_stamp_regressions')))
        L.append('')
        with open(session.path('launch_carto_loc.md'), 'w') as fh:
            fh.write('\n'.join(L))
        node.destroy_node()
        rclpy.shutdown()

        if not args.hold:
            print('')
            print('checked and shutting down. Run with --hold to keep localization up.')
            return 0 if report.get('ok') else 1
        print('')
        print('Cartographer localization is up - leave this running. Ctrl+C or SIGTERM to stop.')
        try:
            while True:
                time.sleep(0.5)
        except KeyboardInterrupt:
            print('')
        return 0 if report.get('ok') else 1
    except KeyboardInterrupt as exc:
        print('interrupted (%s), stopping the localization nodes' % (exc or 'Ctrl+C'))
        return 130
    finally:
        for pf in reversed(procs):
            stop(pf)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
