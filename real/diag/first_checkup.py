#!/usr/bin/env python3
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REAL = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import diaglib
import ackermann_test as at

import rclpy


def run_tool(name, cmd, logfile):
    print('')
    print('--- %s ---' % name, flush=True)
    with open(logfile, 'w') as fh:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, bufsize=1)
        for line in proc.stdout:
            fh.write(line)
            sys.stdout.write('    ' + line)
            sys.stdout.flush()
        proc.wait()
    return proc.returncode


def load(path):
    try:
        with open(path) as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return {}


def stop_check(session, speed, hold_s):
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    out = {'commanded': speed}
    rig = None
    try:
        rig = at.Rig(session)
        rig.spin(1.5)
        if not rig.wait_for('/odom', lambda: rig.odom, 10.0):
            out['why'] = 'no odometry'
            return out
        t0 = time.time()
        peak = 0.0
        while time.time() - t0 < hold_s:
            rig.publish(speed, 0.0)
            rig.spin(0.05)
            if rig.odom is not None:
                peak = max(peak, abs(rig.odom.twist.twist.linear.x))
        out['peak_speed'] = round(peak, 4)
        rig.publish(0.0, 0.0)
        t1 = time.time()
        still = None
        while time.time() - t1 < 3.0:
            rig.publish(0.0, 0.0)
            rig.spin(0.02)
            if rig.odom is not None and abs(rig.odom.twist.twist.linear.x) < 0.03:
                still = time.time() - t1
                break
        out['time_to_still_s'] = None if still is None else round(still, 3)
    except Exception as exc:
        out['why'] = '%s: %s' % (type(exc).__name__, exc)
    finally:
        if rig is not None:
            try:
                rig.halt(10)
            except Exception:
                pass
            rig.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return out


def verdicts(probe, ack, stop, sim, want=None):
    rows = []
    want = want or {}
    seen = probe.get('topics_seen') or []
    ack_cmd = want.get('ack_cmd', '/limo/ack_cmd')

    scan = probe.get('scan') or {}
    beams = scan.get('beams')
    rows.append(('라이다 /scan 수신',
                 'PASS' if beams else 'FAIL',
                 'frame %s, beams %s' % (scan.get('frame_id'), beams),
                 '수업 bringup 이 떠 있는지, 라이다 전원·USB 를 확인한다'))

    tf = (probe.get('base_link_to_lidar') or {})
    rows.append(('base_link -> 라이다 TF',
                 'PASS' if tf.get('ok') else 'FAIL',
                 str(tf.get('chain') or tf.get('why')),
                 'static_transform_publisher 로 실측값을 발행한다(런북 부록 B)'))

    pairs = ((probe.get('tf') or {}).get('dynamic_pairs') or {})
    od = pairs.get('odom->base_link') or {}
    bad = sum((od.get('anomalies') or {}).values()) if isinstance(od.get('anomalies'), dict) else 0
    rows.append(('odom -> base_link 단일 발행',
                 'PASS' if od.get('count') and not bad else 'FAIL',
                 '%s 건, 역행 %s' % (od.get('count'), bad),
                 '드라이버와 EKF 가 둘 다 TF 를 내는 상태다. 담당자에게 한쪽을 끄게 한다'))

    st = probe.get('limo_status') or {}
    mode = ack.get('motion_mode')
    want = ack.get('motion_mode_expected', 1)
    if sim:
        rows.append(('/limo_status motion_mode', 'SKIP', '시뮬에서는 발행되지 않는다',
                     '실차에서만 확인한다'))
    elif st.get('status') == 'missing':
        rows.append(('/limo_status motion_mode', 'WARN', '토픽이 없다',
                     '런북 1단계의 수동 모드 확인을 하고 주행 명령에 '
                     '--manual-mode-confirmed 를 붙인다'))
    else:
        rows.append(('/limo_status motion_mode',
                     'PASS' if mode == want else 'FAIL',
                     'motion_mode %s (기대 %s)' % (mode, want),
                     '리모컨으로 Ackermann 모드로 바꾼다(소프트웨어로는 못 바꾼다)'))

    if not sim:
        fields = (st.get('fields') or {}) if isinstance(st, dict) else {}
        ctl = fields.get('control_mode')
        if ctl is None:
            rows.append(('control_mode (명령 모드)', 'WARN', '값을 못 읽었다',
                         '호스트에서 ros2 topic echo /limo_status 로 control_mode 를 본다'))
        else:
            rows.append(('control_mode (명령 모드)', 'PASS' if ctl == 1 else 'FAIL',
                         'control_mode %s (기대 1, 리모컨이 켜져 있으면 3)' % ctl,
                         '리모컨을 끄고 Ackermann 드라이버를 다시 켠다'))
        rows.append(('중계 토픽 %s' % ack_cmd, 'PASS' if ack_cmd in seen else 'WARN',
                     '있음' if ack_cmd in seen else '없음',
                     'bringup 의 중계 노드(twist_to_ack)가 떠 있는지 본다 — '
                     '없으면 /cmd_vel 이 드라이버에 닿지 않는다'))

    straight = ack.get('straight') or []
    moved = max([abs(r.get('v_odom_mean') or 0.0) for r in straight], default=0.0)
    rows.append(('전진 명령에 바퀴가 돈다',
                 'PASS' if moved > 0.05 else 'FAIL',
                 '최대 실측 %.3f m/s' % moved,
                 '배터리 전압과 리모컨 모드를 확인한다. 바퀴가 안 돌면 주행하지 않는다'))

    summary = ack.get('curvature_summary') or {}
    sides = {}
    for entry in summary.values():
        for side, s in (entry.get('per_side') or {}).items():
            sides[side] = s.get('kappa_realized_max')
    if 'left' in sides and 'right' in sides:
        rows.append(('좌·우 조향이 모두 실현된다', 'PASS',
                     'left %.2f / right %.2f 1/m' % (sides['left'], sides['right']),
                     '-'))
    else:
        rows.append(('좌·우 조향이 모두 실현된다', 'WARN',
                     '측정값 없음 (%s)' % (', '.join(sides) or '없음'),
                     'z:+0.4 에 앞바퀴가 왼쪽, z:-0.4 에 오른쪽으로 꺾이는지 눈으로 본다'))

    tts = stop.get('time_to_still_s')
    rows.append(('0 명령에 멎는다',
                 'PASS' if tts is not None and tts < 1.0 else 'FAIL',
                 '실측 최고 %.3f m/s, 정지까지 %s s'
                 % (stop.get('peak_speed') or 0.0, tts),
                 '드라이버 명령 타임아웃이 길다. 바닥 주행을 하지 않고 담당자에게 알린다'))
    return rows


def main():
    ap = diaglib.base_parser('first checkup in one command: sensors, TF, drive mode, '
                             'zero-command stop and steering direction, as PASS/FAIL')
    ap.add_argument('--speed', type=float, default=0.2,
                    help='speed for the zero-command stop check')
    ap.add_argument('--hold', type=float, default=2.5,
                    help='seconds to hold that speed before commanding zero')
    ap.add_argument('--skip-motion', action='store_true',
                    help='sensors and TF only, no wheel motion')
    args = ap.parse_args()
    if args.timeout is None:
        args.timeout = 900.0
    session = diaglib.Session(args, 'first_checkup', drives=not args.skip_motion)
    cfg_path = session.cfg_path
    logdir = session.logdir
    common = ['--config', cfg_path, '--logdir', logdir]
    if session.sim:
        common += ['--sim']
    common += ['--yes']

    bar = '=' * 72
    print(bar)
    print('  처음 점검 — 바퀴를 받침대에 띄우고, 비상정지 담당자를 세운 뒤 진행한다.')
    print('  이 명령은 바퀴를 %.1f m/s 로 돌린다. 차가 바닥에 있으면 지금 Ctrl+C 를 누른다.'
          % args.speed)
    print(bar, flush=True)
    if not args.skip_motion:
        for left in range(10, 0, -2):
            print('  %d s 후 시작' % left, flush=True)
            time.sleep(2.0)

    probe_rc = run_tool('센서·TF 점검 (topic_probe.py)',
                        [sys.executable, '-u', os.path.join(HERE, 'topic_probe.py'),
                         '--window', '8'] + common,
                        os.path.join(logdir, 'checkup_probe.log'))
    probe = load(os.path.join(logdir, 'probe.json'))

    stop = {}
    ack = {}
    if not args.skip_motion:
        print('')
        print('--- 0 명령 정지 확인 ---', flush=True)
        stop = stop_check(session, args.speed, args.hold)
        print('    %s' % json.dumps(stop), flush=True)
        run_tool('전진·조향 확인 (ackermann_test.py --stand)',
                 [sys.executable, '-u', os.path.join(HERE, 'ackermann_test.py'),
                  '--stand', '--max-speed', '%.2f' % args.speed] + common,
                 os.path.join(logdir, 'checkup_ackermann.log'))
        ack = load(os.path.join(logdir, 'ackermann_test.json'))

    rows = verdicts(probe, ack, stop, session.sim, session.cfg.get('topics') or {})
    fails = [r for r in rows if r[1] == 'FAIL']
    warns = [r for r in rows if r[1] == 'WARN']
    print('')
    print(bar)
    print('  처음 점검 요약')
    print(bar)
    for name, verdict, detail, action in rows:
        print('  %-6s %-26s %s' % (verdict, name, detail))
        if verdict in ('FAIL', 'WARN'):
            print('         다음 행동: %s' % action)
    print(bar)
    if fails:
        print('  판정: FAIL (%d 항목). 바닥 주행을 하지 않는다.' % len(fails))
    elif warns:
        print('  판정: PASS, 확인 필요 %d 항목. 위 다음 행동을 처리한 뒤 주행한다.' % len(warns))
    else:
        print('  판정: PASS. 다음은 매핑이다 — ros2 launch real/launch/mapping.launch.py')
    print('  기록: %s' % logdir)
    print(bar, flush=True)
    with open(os.path.join(logdir, 'first_checkup.json'), 'w') as fh:
        json.dump({'rows': [{'check': r[0], 'verdict': r[1], 'detail': r[2]} for r in rows],
                   'fails': len(fails), 'warns': len(warns), 'probe_rc': probe_rc,
                   'stop': stop, 'sim': session.sim, 'config': cfg_path}, fh, indent=2)
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
