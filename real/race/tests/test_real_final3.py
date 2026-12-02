#!/usr/bin/env python3
import json
import math
import os
import shutil
import sys
import tempfile

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REAL = os.path.dirname(RACE)
REPO = os.path.dirname(REAL)
sys.path.insert(0, RACE)
sys.path.insert(0, os.path.join(REAL, 'diag'))
sys.path.insert(0, os.path.join(REAL, 'launch'))
import bringup_parts as bp
import diaglib
import handover_check as hc
import limo_ops as lo
import load_sampler as ls

FAILS = []
ACCOUNT = 'agi' + 'lex'


def check(name, got, want):
    ok = got == want
    print('%-72s got %-30s want %-26s %s'
          % (name, str(got)[:30], str(want)[:26], 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def t_1_bringup_finds_the_class_files():
    shares = {'limo_base': '/opt/ros/humble/share/limo_base',
              'limo_bringup': '/opt/ros/humble/share/limo_bringup'}
    present = {'/opt/ros/humble/share/limo_base/launch/limo_base_ackerman.launch.py',
               '/opt/ros/humble/share/limo_bringup/launch/limo_lidar.launch.py'}

    def lookup(pkg):
        if pkg not in shares:
            raise RuntimeError('not installed')
        return shares[pkg]

    found = bp.resolve('driver', bp.driver_candidates('PRO'), lookup, env={},
                       exists=lambda p: p in present)
    check('driver launch is the class ackermann launch file', found['path'],
          '/opt/ros/humble/share/limo_base/launch/limo_base_ackerman.launch.py')
    check('and it names the package it came from', found['package'], 'limo_base')
    found = bp.resolve('lidar', bp.LIDAR_LAUNCH, lookup, env={},
                       exists=lambda p: p in present)
    check('lidar launch is found too', found['path'],
          '/opt/ros/humble/share/limo_bringup/launch/limo_lidar.launch.py')
    found = bp.resolve('ekf', bp.EKF_PARAMS, lookup, env={}, exists=lambda p: False)
    check('a missing ekf config is reported, not guessed', found['path'], None)
    check('the message says how to point at it by hand',
          'LIMO_EKF_PARAMS' in bp.next_step(found), True)
    found = bp.resolve('urdf', bp.URDF_XACRO, lookup,
                       env={'LIMO_URDF': '/tmp/mine.xacro'},
                       exists=lambda p: p == '/tmp/mine.xacro')
    check('an environment override wins', (found['path'], found['source']),
          ('/tmp/mine.xacro', 'env'))
    found = bp.resolve('urdf', bp.URDF_XACRO, lookup,
                       env={'LIMO_URDF': '/tmp/typo.xacro'}, exists=lambda p: False)
    check('a wrong override is a clear failure, not a silent fallback',
          found['path'] is None and 'does not exist' in found['why'], True)
    check('every kind has an override key', sorted(bp.ENV_KEYS),
          ['driver', 'ekf', 'lidar', 'urdf'])


def t_2_bringup_static_tf_uses_the_measured_mount():
    with open(os.path.join(REAL, 'config', 'robot.yaml')) as fh:
        cfg = yaml.safe_load(fh)
    args = bp.static_tf_args(cfg)
    check('static TF falls back to base_link -> laser_link', args[-2:],
          ['base_link', 'laser_link'])
    check('x comes from the config', float(args[0]), float(cfg['body']['lidar_x_m']))
    check('nine arguments: xyz rpy parent child', len(args), 8)


def t_3_mapping_verdict_blocks_a_warn_path():
    tmp = tempfile.mkdtemp()
    try:
        check('no report at all is not a PASS', lo.path_verdict(tmp)[0], 'MISSING')
        with open(os.path.join(tmp, 'precompute_real.json'), 'w') as fh:
            json.dump({'verdict': 'WARN',
                       'warnings': ['max |kappa| 125.75 over the steering limit 2.06',
                                    'body clearance 0.0500 m under 0.07 m']}, fh)
        verdict, warnings = lo.path_verdict(tmp)
        check('a WARN report is read as WARN', verdict, 'WARN')
        check('the warnings come through', len(warnings), 2)
        lines = lo.verdict_lines(verdict, warnings, '/maps/track', tmp)
        text = '\n'.join(lines)
        check('the banner does not say PASS', 'PASS' in text, False)
        check('the banner says WARN', 'WARN' in text, True)
        check('it says not to drive', '주행하지 않는다' in text, True)
        check('it tells the driver to map again', '매핑을 다시 한다' in text, True)
        check('it keeps the path_only escape hatch', 'path_only:=true' in text, True)
        with open(os.path.join(tmp, 'precompute_real.json'), 'w') as fh:
            json.dump({'verdict': 'PASS', 'warnings': ''}, fh)
        check('a PASS report stays a PASS', lo.path_verdict(tmp)[0], 'PASS')
        with open(os.path.join(tmp, 'precompute_real.json'), 'w') as fh:
            fh.write('{ not json')
        check('a broken report is not a PASS', lo.path_verdict(tmp)[0], 'MISSING')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def t_4_handover_check_reads_the_car_state():
    with open(os.path.join(REAL, 'config', 'robot.yaml')) as fh:
        cfg = yaml.safe_load(fh)
    topics = cfg['topics']
    want = {'scan': topics['scan'], 'odom': topics['odom'], 'imu': topics['imu'],
            'filtered': diaglib.filtered_odom_names(topics),
            'cmd_vel': topics['cmd_vel'], 'ack_cmd': topics['ack_cmd'],
            'limo_status': topics['limo_status'], 'lidar': cfg['lidar'],
            'relay': True, 'config_name': 'robot.yaml'}
    scan = {'beams': 249, 'angle_min': -1.9199, 'angle_max': 1.9083,
            'angle_increment': 0.015438, 'range_min': 0.01, 'range_max': 64.0}
    env = {'user': 'wego', 'home': '/home/wego', 'domain': ''}
    good = {'/scan': 10.0, '/odom': 50.0, '/imu': 100.0, '/odometry/filtered': 30.0}
    seen = list(good) + ['/limo/ack_cmd', '/limo_status']
    status = {'motion_mode': 1, 'control_mode': 1, 'battery_voltage': 11.8}
    rows = {r[0]: r[1] for r in hc.verdict_rows(env, seen, good, status, want, 10.0, 'PRO', scan, 1)}
    check('a healthy car has no FAIL', [k for k, v in rows.items() if v == 'FAIL'], [])
    check('ackermann motion mode passes', rows['motion_mode (Ackermann)'], 'PASS')
    check('command control mode passes', rows['control_mode (명령 모드)'], 'PASS')

    rows = {r[0]: (r[1], r[3]) for r in hc.verdict_rows(
        env, seen, {'/scan': 10.0, '/imu': 100.0}, status, want, 10.0, 'PRO', scan, 1)}
    check('no /odom is a FAIL', rows['/odom 수신'][0], 'FAIL')
    check('and it names the ackermann driver',
          'limo_ackerman_base' in rows['/odom 수신'][1], True)

    rows = {r[0]: (r[1], r[3]) for r in hc.verdict_rows(
        env, seen, good, {'motion_mode': 1, 'control_mode': 3, 'battery_voltage': 11.8},
        want, 10.0, 'PRO', scan, 1)}
    check('remote control on (control_mode 3) is a FAIL',
          rows['control_mode (명령 모드)'][0], 'FAIL')
    check('and it says to turn the remote off',
          '리모컨을 끄고' in rows['control_mode (명령 모드)'][1], True)

    rows = {r[0]: r[1] for r in hc.verdict_rows(
        env, seen, good, {'motion_mode': 0, 'control_mode': 1, 'battery_voltage': 11.8},
        want, 10.0, 'PRO', scan, 1)}
    check('four-wheel-diff mode is a FAIL', rows['motion_mode (Ackermann)'], 'FAIL')

    rows = {r[0]: r[1] for r in hc.verdict_rows(env, seen, good, None, want, 10.0, 'PRO', scan, 1)}
    check('no /limo_status is a FAIL', rows['/limo_status'], 'FAIL')

    rows = {r[0]: r[1] for r in hc.verdict_rows(
        {'user': 'wego', 'home': '/home/wego', 'domain': '7'}, seen, good, status,
        want, 10.0, 'PRO', scan, 1)}
    check('a non-zero ROS_DOMAIN_ID is a WARN, not a silent pass',
          rows['ROS_DOMAIN_ID'], 'WARN')

    rows = {r[0]: r[1] for r in hc.verdict_rows(
        env, ['/scan', '/odom'], good, status, want, 10.0, 'PRO', scan, 1)}
    check('a missing relay topic is a FAIL', rows['중계 토픽 존재'], 'FAIL')


def t_5_load_sampler_summarises_what_the_next_session_needs():
    samples = [{'t': 0, 'cpu_pct': 40.0, 'cores': 6,
                'procs': {'race_node_real.py': 90.0, 'amcl': 30.0},
                'topics': {'/scan': 9.8, '/odometry/filtered': 29.0},
                'race': {'plan_age': 0.2, 'scan_ms': 12.0}},
               {'t': 5, 'cpu_pct': 80.0, 'cores': 6,
                'procs': {'race_node_real.py': 120.0, 'amcl': 35.0},
                'topics': {'/scan': 9.1, '/odometry/filtered': 25.0},
                'race': {'plan_age': 0.5, 'scan_ms': 30.0}}]
    text = ls.summarize(samples, ['/scan', '/odometry/filtered'])
    for needle in ('전체 CPU', 'race_node_real.py', '/scan', '/odometry/filtered',
                   'plan_age', 'scan_ms'):
        check('the summary reports %s' % needle, needle in text, True)
    check('it reports the worst total CPU', '최대 80%' in text, True)
    check('an empty run does not crash', '표본이 없다' in ls.summarize([], []), True)
    check('p95 of one sample is that sample', ls.pct([7.0], 0.95), 7.0)
    check('the launch passes the filtered odometry topic to the sampler',
          '/odometry/filtered' in lo.sampler_cmd(REPO, '/tmp/x',
                                                 os.path.join(REAL, 'config',
                                                              'robot.yaml'))[-3], True)


def t_6_no_hardcoded_robot_account():
    bad = []
    for root, dirs, files in os.walk(REPO):
        dirs[:] = [d for d in dirs
                   if d not in ('.git', 'logs', 'build', 'install', 'log', 'src',
                                '__pycache__', 'complete', 'mapping_config')]
        for name in files:
            if not name.endswith(('.py', '.sh', '.md', '.yaml')):
                continue
            path = os.path.join(root, name)
            if os.path.abspath(path) == os.path.abspath(__file__):
                continue
            try:
                with open(path, encoding='utf-8', errors='replace') as fh:
                    for i, line in enumerate(fh, 1):
                        if '/home/' + ACCOUNT in line or ACCOUNT + '@' in line:
                            bad.append('%s:%d' % (os.path.relpath(path, REPO), i))
            except OSError:
                continue
    check('no hardcoded factory account outside the class sources', bad, [])


def t_7_filtered_odometry_accepts_both_names():
    with open(os.path.join(REAL, 'config', 'robot.yaml')) as fh:
        cfg = yaml.safe_load(fh)
    names = diaglib.filtered_odom_names(cfg['topics'])
    check('the EKF topic the real car publishes is first', names[0], '/odometry/filtered')
    check('the old name is still accepted', '/odom/filtered' in names, True)

    class FakeNode(object):
        def __init__(self, topics):
            self.topics = topics

        def get_topic_names_and_types(self):
            return [(t, ['nav_msgs/msg/Odometry']) for t in self.topics]

        def count_publishers(self, _t):
            return 1

    picked, _ = diaglib.pick_odom_topic(FakeNode(['/odom', '/odometry/filtered']),
                                        cfg['topics'])
    check('the real car: the EKF output is used', picked, '/odometry/filtered')
    picked, _ = diaglib.pick_odom_topic(FakeNode(['/odom', '/odom/filtered']),
                                        cfg['topics'])
    check('the simulator name is used when that is what exists', picked, '/odom/filtered')
    picked, _ = diaglib.pick_odom_topic(FakeNode(['/odom']), cfg['topics'])
    check('no EKF at all: fall back to raw odometry', picked, '/odom')


def main():
    for fn in (t_1_bringup_finds_the_class_files,
               t_2_bringup_static_tf_uses_the_measured_mount,
               t_3_mapping_verdict_blocks_a_warn_path,
               t_4_handover_check_reads_the_car_state,
               t_5_load_sampler_summarises_what_the_next_session_needs,
               t_6_no_hardcoded_robot_account,
               t_7_filtered_odometry_accepts_both_names):
        print('')
        print('== %s ==' % fn.__name__)
        fn()
    print('')
    if FAILS:
        print('%d FAILURES: %s' % (len(FAILS), ', '.join(FAILS)))
        return 1
    print('all checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
