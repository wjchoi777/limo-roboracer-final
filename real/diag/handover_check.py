#!/usr/bin/env python3
import argparse
import getpass
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REAL_DIR = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import diaglib

DEFAULT_CONFIG = os.path.join(REAL_DIR, 'config', 'robot.yaml')


def verdict_rows(env, topics_seen, rates, status, want, odom_min_hz):
    rows = []
    rows.append(('계정', 'PASS' if env['user'] else 'FAIL', 'whoami=%s, HOME=%s'
                 % (env['user'], env['home']),
                 '로봇 계정으로 ssh 했는지 확인한다'))
    domain = env['domain']
    rows.append(('ROS_DOMAIN_ID',
                 'PASS' if domain in ('', '0') else 'WARN',
                 '%s (bringup 기본값 0)' % (domain if domain != '' else '미설정 = 0'),
                 '컨테이너와 호스트의 값이 같아야 토픽이 보인다. '
                 'sudo docker 명령에 -e ROS_DOMAIN_ID=%s 를 맞춘다' % (domain or '0')))

    for key, name in (('scan', want['scan']), ('odom', want['odom']), ('imu', want['imu'])):
        hz = rates.get(name)
        if key == 'odom':
            ok = hz is not None and hz >= odom_min_hz
            detail = '%s %s Hz (최소 %.0f Hz)' % (name, diaglib.fmt(hz, 1), odom_min_hz)
            action = ('Ackermann 드라이버가 /odom 을 내지 않는다. 리모컨을 끄고 '
                      'limo_ackerman_base 를 켠다(teleop_launch 의 limo_base 와 동시 실행 불가)')
        else:
            ok = hz is not None and hz > 0.0
            detail = '%s %s Hz' % (name, diaglib.fmt(hz, 1))
            action = '%s 를 내는 노드를 켠다(라이다/드라이버 전원과 USB)' % name
        rows.append(('%s 수신' % name, 'PASS' if ok else 'FAIL', detail, action))

    filtered = [n for n in want['filtered'] if rates.get(n)]
    rows.append(('EKF 출력', 'PASS' if filtered else 'WARN',
                 '%s' % (', '.join('%s %.1f Hz' % (n, rates[n]) for n in filtered)
                         or '없음 (확인한 이름: %s)' % ', '.join(want['filtered'])),
                 'EKF 가 없으면 주행 코드는 %s 로 속도를 측정한다' % want['odom']))

    cmd_seen = want['ack_cmd'] in topics_seen
    rows.append(('중계 토픽 존재', 'PASS' if cmd_seen else 'WARN',
                 '%s %s' % (want['ack_cmd'], '있음' if cmd_seen else '없음'),
                 'bringup 의 중계 노드(twist_to_ack)가 떠 있는지 확인한다'))

    if status is None:
        rows.append(('/limo_status', 'FAIL', '%s 없음' % want['limo_status'],
                     '드라이버가 떠 있는지, 컨테이너라면 '
                     'source real/race/tools/overlay.sh 로 limo_msgs 를 불러온다'))
    elif status.get('error'):
        rows.append(('/limo_status', 'WARN', status['error'],
                     'limo_msgs 를 못 읽었다. 호스트에서 ros2 topic echo %s 로 직접 본다'
                     % want['limo_status']))
    else:
        mode, ctl = status.get('motion_mode'), status.get('control_mode')
        rows.append(('motion_mode (Ackermann)', 'PASS' if mode == 1 else 'FAIL',
                     'motion_mode %s (기대 1)' % mode,
                     '리모컨으로 Ackermann 모드로 바꾼다(소프트웨어로는 못 바꾼다)'))
        rows.append(('control_mode (명령 모드)', 'PASS' if ctl == 1 else 'FAIL',
                     'control_mode %s (기대 1, 리모컨이 켜져 있으면 3)' % ctl,
                     '리모컨을 끄고 드라이버를 다시 켠다. control_mode 3 이면 명령을 무시한다'))
        volts = status.get('battery_voltage')
        rows.append(('배터리', 'PASS' if (volts or 0) >= 11.0 else 'WARN',
                     '%s V' % diaglib.fmt(volts, 2),
                     '11 V 아래면 충전한다. 전압이 낮으면 조향과 속도가 모자란다'))
    return rows


def collect(window, want, config_path):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy,
                           QoSDurabilityPolicy)
    sensor = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                        durability=QoSDurabilityPolicy.VOLATILE,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=10)

    class Probe(Node):
        def __init__(self):
            super().__init__('limo_handover_check')
            self.counts = {}
            self.t0 = {}
            self.status = None
            self.status_error = None
            self.seen = []

        def watch_all(self):
            from rosidl_runtime_py.utilities import get_message
            names = dict(self.get_topic_names_and_types())
            self.seen = sorted(names)
            for topic in [want['scan'], want['odom'], want['imu']] + list(want['filtered']):
                if topic in names:
                    try:
                        self.create_subscription(get_message(names[topic][0]), topic,
                                                 self._count(topic), sensor)
                    except Exception as exc:
                        self.status_error = '%s: %s' % (topic, exc)
            topic = want['limo_status']
            if topic in names:
                try:
                    self.create_subscription(get_message(names[topic][0]), topic,
                                             self._status, sensor)
                except Exception as exc:
                    self.status_error = 'limo_msgs: %s' % exc

        def _count(self, topic):
            def cb(_msg):
                self.counts[topic] = self.counts.get(topic, 0) + 1
                self.t0.setdefault(topic, time.time())
            return cb

        def _status(self, msg):
            self.status = {'motion_mode': int(getattr(msg, 'motion_mode', -1)),
                           'control_mode': int(getattr(msg, 'control_mode', -1)),
                           'battery_voltage': float(getattr(msg, 'battery_voltage', 0.0)),
                           'error_code': int(getattr(msg, 'error_code', -1))}

    rclpy.init()
    node = Probe()
    try:
        t_end = time.time() + 3.0
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.2)
        node.watch_all()
        t_end = time.time() + window
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
        rates = {}
        for topic, n in node.counts.items():
            dt = time.time() - node.t0.get(topic, time.time())
            rates[topic] = (n - 1) / dt if n > 1 and dt > 0 else 0.0
        status = node.status
        if status is None and node.status_error:
            status = {'error': node.status_error}
        return node.seen, rates, status
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(argv=None):
    ap = argparse.ArgumentParser(
        description='car handover check: account, ROS_DOMAIN_ID, drive mode, /odom rate '
                    'and the topics the stack needs, as PASS/FAIL with the next action')
    ap.add_argument('--config', default=DEFAULT_CONFIG)
    ap.add_argument('--window', type=float, default=5.0)
    ap.add_argument('--json')
    args = ap.parse_args(argv)

    import yaml
    with open(args.config) as fh:
        cfg = yaml.safe_load(fh) or {}
    topics = cfg.get('topics') or {}
    want = {'scan': topics.get('scan', '/scan'), 'odom': topics.get('odom', '/odom'),
            'imu': topics.get('imu', '/imu'),
            'filtered': diaglib.filtered_odom_names(topics),
            'cmd_vel': topics.get('cmd_vel', '/cmd_vel'),
            'ack_cmd': topics.get('ack_cmd', '/limo/ack_cmd'),
            'limo_status': topics.get('limo_status', '/limo_status')}
    odom_min_hz = float(((cfg.get('race') or {}).get('selfcheck') or {})
                        .get('odom_min_hz', 10.0))
    try:
        user = getpass.getuser()
    except Exception:
        user = os.environ.get('USER', '')
    env = {'user': user, 'home': os.environ.get('HOME', ''),
           'domain': os.environ.get('ROS_DOMAIN_ID', '')}

    bar = '=' * 72
    print(bar)
    print('  차 받을 때 점검 — %.0f s 동안 토픽을 듣는다. 차는 움직이지 않는다.' % args.window)
    print(bar, flush=True)
    seen, rates, status = collect(args.window, want, args.config)
    rows = verdict_rows(env, seen, rates, status, want, odom_min_hz)

    fails = [r for r in rows if r[1] == 'FAIL']
    warns = [r for r in rows if r[1] == 'WARN']
    print('')
    print(bar)
    for name, verdict, detail, action in rows:
        print('  %-6s %-24s %s' % (verdict, name, detail))
        if verdict in ('FAIL', 'WARN'):
            print('         다음 행동: %s' % action)
    print(bar)
    if fails:
        print('  판정: FAIL (%d 항목). 위 다음 행동을 처리한 뒤 다시 실행한다.' % len(fails))
    elif warns:
        print('  판정: PASS, 확인 필요 %d 항목.' % len(warns))
        print('  다음 행동: ros2 launch real/launch/checkup.launch.py')
    else:
        print('  판정: PASS. 다음 행동: ros2 launch real/launch/checkup.launch.py')
    print(bar, flush=True)
    if args.json:
        with open(args.json, 'w') as fh:
            json.dump({'env': env, 'rates': rates, 'status': status,
                       'rows': [{'check': r[0], 'verdict': r[1], 'detail': r[2]}
                                for r in rows]}, fh, indent=2)
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
