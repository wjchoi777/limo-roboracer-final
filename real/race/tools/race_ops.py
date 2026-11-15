#!/usr/bin/env python3
import os
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REAL = os.path.dirname(RACE)
sys.path.insert(0, os.path.join(REAL, 'diag'))
import diaglib

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

STATE_KR = {
    'init': '시작 준비',
    'localization_converging': '위치추정 수렴 대기',
    'wait': '출발 대기',
    'run': '주행',
    'hold': '정지 유지',
    'done': '종료',
    'stopped': '정지',
    'estop': '비상정지',
    'rejoin': '경로 복귀',
    'blocked': '앞이 막힘',
    'no_plan': '첫 계획 대기',
    'plan_stale': '계획 지연 대기',
    'scan_stale': '스캔 대기',
    'slow_tf': 'TF 지연',
    'localization_untrusted': '위치추정 수렴 대기',
    'dynamic_stop': '앞차 때문에 정지',
    'tf_lost': 'TF 끊김',
    'input_lost': '센서 입력 끊김',
    'nonfinite': '값 이상, 정지',
    'recover': '복구 중',
}


def repose_allowed(state):
    if not state:
        return False, '/race/state 가 아직 없다. 주행 노드가 떠 있는지 확인한다'
    if state.get('estop') == '1':
        return True, '비상정지 상태'
    if state.get('started') == '1':
        return False, ('주행 중에는 위치 재설정을 받지 않는다. 먼저 비상정지를 보낸다: '
                       'ros2 topic pub --once /race/estop std_msgs/msg/Bool "{data: true}"')
    return True, '출발 대기 상태'


def parse_state(data):
    out = {}
    for token in data.split():
        if '=' in token:
            key, value = token.split('=', 1)
            out[key] = value
    return out


class Ops(Node):
    def __init__(self, cfg_path, map_name, sim, repose_cmd):
        super().__init__('race_ops')
        self.cfg_path = cfg_path
        self.map_name = map_name
        self.sim = sim
        self.repose_cmd = repose_cmd
        self.last_key = None
        self.last_print = 0.0
        self.repose_busy = False
        self.repose_count = 0
        self.state = {}
        self.create_subscription(String, '/race/state', self.on_state, 10)
        self.create_subscription(Bool, '/race/repose', self.on_repose, 10)
        self.create_timer(2.0, self.heartbeat)
        self.seen_state = False
        self.t0 = time.time()

    def on_state(self, msg):
        self.seen_state = True
        st = parse_state(msg.data)
        self.state = st
        key = (st.get('state'), st.get('started'), st.get('estop'), st.get('laps'),
               st.get('finished'))
        now = time.time()
        if key == self.last_key and now - self.last_print < 10.0:
            return
        self.last_key = key
        self.last_print = now
        name = STATE_KR.get(st.get('state', ''), st.get('state', '?'))
        line = ('[상태] %s | 랩 %s | 비상정지 %s | 출발 %s | 명령 %s | 위치 %s | 경과 %s s'
                % (name, st.get('laps', '?'), st.get('estop', '?'), st.get('started', '?'),
                   st.get('cmd', '?'), st.get('pose', '?'), st.get('run_s', '?')))
        print(line, flush=True)
        if st.get('state') == 'wait' and st.get('started') == '0':
            print('       출발 신호: ros2 topic pub --once /race/go std_msgs/msg/Bool "{data: true}"',
                  flush=True)
        if st.get('estop') == '1':
            print('       비상정지 걸림. 해제: '
                  'ros2 topic pub --once /race/estop std_msgs/msg/Bool "{data: false}"', flush=True)
            print('       해제한 뒤 출발을 다시 보낸다: '
                  'ros2 topic pub --once /race/go std_msgs/msg/Bool "{data: true}"', flush=True)

    def heartbeat(self):
        if self.seen_state or time.time() - self.t0 < 20.0:
            return
        if int(time.time() - self.t0) % 20 < 3:
            print('[상태] /race/state 가 아직 없다. 주행 노드의 자가 점검 출력을 확인한다.',
                  flush=True)

    def on_repose(self, msg):
        if not msg.data or self.repose_busy:
            return
        allowed, why = repose_allowed(self.state)
        if not allowed:
            print('[위치 재설정] 거부: %s' % why, flush=True)
            return
        self.repose_busy = True
        self.repose_count += 1
        threading.Thread(target=self.run_repose, daemon=True).start()

    def run_repose(self):
        print('[위치 재설정] 저장된 출발 위치로 AMCL 을 다시 심는다 (%d 번째)'
              % self.repose_count, flush=True)
        try:
            res = subprocess.run(self.repose_cmd, capture_output=True, text=True, timeout=120)
            for line in (res.stdout + res.stderr).splitlines():
                print('       %s' % line, flush=True)
            if res.returncode == 0:
                print('[위치 재설정] PASS — 출발: '
                      'ros2 topic pub --once /race/go std_msgs/msg/Bool "{data: true}"', flush=True)
            else:
                print('[위치 재설정] 실패 또는 경고 (exit %d). 차를 표시 위치에 다시 맞추고 '
                      '같은 명령을 한 번 더 보낸다.' % res.returncode, flush=True)
        except subprocess.TimeoutExpired:
            print('[위치 재설정] 120 s 안에 끝나지 않았다. AMCL 이 살아 있는지 확인한다.',
                  flush=True)
        finally:
            self.repose_busy = False


def main():
    ap = diaglib.base_parser('print the race state in plain words and re-seed AMCL '
                             'when /race/repose arrives')
    ap.add_argument('--map-name', default='track')
    args = ap.parse_args()
    cfg_path = args.config or os.path.join(REAL, 'config', 'robot.yaml')
    repose_cmd = [sys.executable, '-u', os.path.join(HERE, 'set_initialpose.py'),
                  '--config', cfg_path, '--map-name', args.map_name]
    if args.sim:
        repose_cmd += ['--sim', '--yes']
    bar = '=' * 72
    print(bar, flush=True)
    print('  노트북 ssh 터미널에서 보내는 명령 (세 줄)', flush=True)
    print('  출발      : ros2 topic pub --once /race/go std_msgs/msg/Bool "{data: true}"',
          flush=True)
    print('  비상정지  : ros2 topic pub --once /race/estop std_msgs/msg/Bool "{data: true}"',
          flush=True)
    print('  해제      : ros2 topic pub --once /race/estop std_msgs/msg/Bool "{data: false}"',
          flush=True)
    print('  위치 재설정: ros2 topic pub --once /race/repose std_msgs/msg/Bool "{data: true}"',
          flush=True)
    print('  비상정지를 걸었으면 해제한 뒤 출발을 다시 보낸다.', flush=True)
    print(bar, flush=True)
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    diaglib.interrupt_on_signals()
    node = Ops(cfg_path, args.map_name, bool(args.sim), repose_cmd)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
