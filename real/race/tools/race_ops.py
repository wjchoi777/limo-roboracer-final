#!/usr/bin/env python3
import os
import sys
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
    'blocked_creep': '앞이 막혀 서서히 전진',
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
        return False, '주행 중에는 위치 재설정을 받지 않는다. 먼저 stop 을 치고 비상정지를 건다'
    return True, '출발 대기 상태'


def parse_state(data):
    out = {}
    for token in data.split():
        if '=' in token:
            key, value = token.split('=', 1)
            out[key] = value
    return out


class Ops(Node):
    def __init__(self, cfg_path, map_name, sim):
        super().__init__('race_ops')
        self.cfg_path = cfg_path
        self.map_name = map_name
        self.sim = sim
        self.last_key = None
        self.last_print = 0.0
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
            print('       출발: launch 터미널에 go 를 치고 Enter', flush=True)
        if st.get('estop') == '1':
            print('       비상정지 걸림. 해제: launch 터미널에 clear, 그 다음 go', flush=True)

    def heartbeat(self):
        if self.seen_state or time.time() - self.t0 < 20.0:
            return
        if int(time.time() - self.t0) % 20 < 3:
            print('[상태] /race/state 가 아직 없다. 주행 노드의 자가 점검 출력을 확인한다.',
                  flush=True)

    def on_repose(self, msg):
        if not msg.data:
            return
        allowed, why = repose_allowed(self.state)
        if not allowed:
            print('[위치 재설정] 거부: %s' % why, flush=True)
            return
        self.repose_count += 1
        print('[위치 재설정] 주행 노드가 지금 자리를 레이저로 다시 맞춘다 (%d 번째). '
              '통과/거부는 launch 터미널의 "위치 재설정" 줄에 찍힌다' % self.repose_count,
              flush=True)


def main():
    ap = diaglib.base_parser('print the race state in plain words; the race node owns '
                             '/race/repose and is the only /initialpose publisher')
    ap.add_argument('--map-name', default='track')
    args = ap.parse_args()
    cfg_path = args.config or os.path.join(REAL, 'config', 'robot.yaml')
    bar = '=' * 72
    print(bar, flush=True)
    print('  조작은 launch 터미널에 단어를 치고 Enter 한다', flush=True)
    print('  출발 go / 비상정지 stop / 해제 clear / 위치 재설정 pose', flush=True)
    print('  비상정지를 걸었으면 clear 로 해제한 뒤 go 를 다시 친다.', flush=True)
    print('  pose 는 주행 노드 하나가 처리한다 — 지금 자리를 레이저로 맞춘다.', flush=True)
    print('  차를 들어 옮겨 저장된 출발점으로 되돌려야 하면 RUNBOOK 의 '
          'set_initialpose.py 를 손으로 실행한다.', flush=True)
    print('  다른 탭 예비: /race/go, /race/estop, /race/repose 토픽도 그대로 받는다.',
          flush=True)
    print(bar, flush=True)
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    diaglib.interrupt_on_signals()
    node = Ops(cfg_path, args.map_name, bool(args.sim))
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
