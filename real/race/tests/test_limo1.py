#!/usr/bin/env python3
import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REAL = os.path.dirname(RACE)
REPO = os.path.dirname(REAL)
sys.path.insert(0, RACE)
sys.path.insert(0, os.path.join(RACE, 'sim_worlds'))
sys.path.insert(0, os.path.join(REAL, 'diag'))
sys.path.insert(0, os.path.join(REAL, 'launch'))
import ack_bridge as ab
import bringup_parts as bp
import diaglib
import handover_check as hc
import limo_ops as lo
import scan_real_like as srl

FAILS = []

DRIVER = {'wheelbase': 0.2, 'track': 0.172, 'max_inner': 0.48869, 'scale': 2.47}


def check(name, got, want):
    ok = got == want
    print('%-74s got %-26s want %-22s %s'
          % (name, str(got)[:26], str(want)[:22], 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def cdiv(a, b):
    if b == 0.0:
        if a == 0.0:
            return float('nan')
        return math.copysign(float('inf'), a) * math.copysign(1.0, b)
    return a / b


def central_to_inner(central, wheelbase, track):
    return math.copysign(
        math.atan(cdiv(2 * wheelbase * math.sin(abs(central)),
                       2 * wheelbase * math.cos(abs(central))
                       - track * math.sin(abs(central)))),
        central if central == central else 1.0)


def limo1_driver(linear_x, angular_z, d=DRIVER):
    wheelbase, track = d['wheelbase'], d['track']
    r = cdiv(linear_x, angular_z)
    if abs(r) < track / 2.0:
        if r == 0.0:
            r = cdiv(angular_z, abs(angular_z)) * (track / 2.0 + 0.01)
        else:
            r = r / abs(r) * (track / 2.0 + 0.01)
    central = math.atan(cdiv(wheelbase, r))
    if central != central:
        inner = float('nan')
    else:
        inner = central_to_inner(central, wheelbase, track)
        inner = max(-d['max_inner'], min(d['max_inner'], inner))
    return linear_x * 1000.0, (inner / d['scale']) * 1000.0


def t_1_the_limo1_driver_turns_a_zero_twist_into_a_nan_steering_command():
    _, steer = limo1_driver(0.0, 0.0)
    check('(0,0) Twist makes the LIMO1 driver compute 0/0', math.isnan(steer), True)
    speed, steer = limo1_driver(0.5, 0.0)
    check('a straight command is fine without our help', (speed, steer), (500.0, 0.0))


def t_2_our_stop_never_takes_that_path():
    for v, omega in ((0.0, 0.0), (-0.0, 0.0), (0.0, -0.0), (5e-7, 0.0)):
        wire_v, wire_omega = diaglib.stop_safe_cmd(v, omega)
        speed, steer = limo1_driver(wire_v, wire_omega)
        check('stop %s -> driver steering is finite' % (v,), math.isfinite(steer), True)
        check('stop %s -> driver steering is 0' % (v,), round(steer, 9), 0.0)
        check('stop %s -> driver speed rounds to 0 on the wire' % (v,),
              int(speed), 0)
    check('a real command is passed through untouched',
          diaglib.stop_safe_cmd(0.5, 0.25), (0.5, 0.25))
    check('a stand-still turn request is left alone, not rewritten',
          diaglib.stop_safe_cmd(0.0, 0.4), (0.0, 0.4))


def t_3_the_pro_relay_still_sees_the_stop_as_zero():
    check('the stop epsilon converts to an exact zero AckermannDrive',
          ab.convert(diaglib.STOP_SPEED_MPS, 0.0), (0.0, 0.0))
    speed, steer = ab.convert(0.5, 0.5)
    check('normal relay conversion is unchanged',
          (round(speed, 6), round(steer, 8)), (0.5, round(math.atan(0.2 * 0.5 / 0.5), 8)))


def t_4_the_configs_match_the_driver_constants():
    pro = yaml.safe_load(open(os.path.join(REAL, 'config', 'robot.yaml')))
    one = yaml.safe_load(open(os.path.join(REAL, 'config', 'default_LIMO1.yaml')))
    check('LIMO1 config is the LIMO1 model', one['model'], 'LIMO1')
    check('PRO config is the PRO model', pro['model'], 'PRO')
    inner = DRIVER['max_inner']
    radius = DRIVER['wheelbase'] / math.tan(inner) + DRIVER['track'] / 2.0
    central = math.atan(DRIVER['wheelbase'] / radius)
    check('LIMO1 inner steering limit is the driver clamp',
          one['vehicle']['max_inner_steer_rad'], inner)
    check('LIMO1 central steering limit follows from it',
          round(one['vehicle']['max_central_steer_rad'], 4), round(central, 4))
    check('LIMO1 curvature limit follows from the central limit',
          round(one['vehicle']['kappa_max_theoretical'], 3),
          round(math.tan(central) / DRIVER['wheelbase'], 3))
    check('LIMO1 is tighter than PRO, not looser',
          one['vehicle']['kappa_max_theoretical']
          < pro['vehicle']['kappa_max_theoretical'], True)
    for name, cfg in (('PRO', pro), ('LIMO1', one)):
        cap = float(cfg['race']['control']['kappa_max'])
        check('%s command clamp is inside the driver limit' % name,
              cap * 1.05 <= float(cfg['vehicle']['kappa_max_theoretical']), True)
        gate = (float(cfg['vehicle']['kappa_max_theoretical'])
                * float(cfg['race']['path']['kappa_safety_frac']))
        check('%s path gate is inside the driver limit' % name,
              gate < float(cfg['vehicle']['kappa_max_theoretical']), True)
        check('%s lidar mount fallback is the URDF value' % name,
              (cfg['body']['lidar_x_m'], cfg['body']['lidar_z_m']), (0.103, -0.034))
    check('only PRO needs the relay',
          (bp.needs_relay(pro), bp.needs_relay(one)), (True, False))


def t_5_the_launches_and_checks_pick_the_config_by_model():
    check('PRO launches read robot.yaml',
          os.path.basename(lo.config_path(REPO, 'PRO')), 'robot.yaml')
    check('LIMO1 launches read default_LIMO1.yaml',
          os.path.basename(lo.config_path(REPO, 'LIMO1')), 'default_LIMO1.yaml')
    check('the handover check uses the same files',
          (os.path.basename(hc.config_for('PRO')),
           os.path.basename(hc.config_for('LIMO1'))),
          ('robot.yaml', 'default_LIMO1.yaml'))
    check('an unknown model falls back to the PRO config',
          os.path.basename(hc.config_for('nonsense')), 'robot.yaml')


def t_6_bringup_picks_the_driver_launch_by_model():
    shares = {'limo_base': '/s/limo_base', 'robot_localization': '/s/robot_localization'}
    present = {'/s/limo_base/launch/limo_base.launch.py',
               '/s/limo_base/launch/limo_base_ackerman.launch.py',
               '/s/robot_localization/params/limo_ekf.yaml'}

    def lookup(pkg):
        if pkg not in shares:
            raise RuntimeError('not installed')
        return shares[pkg]

    found = bp.resolve('driver', bp.driver_candidates('LIMO1'), lookup, env={},
                       exists=lambda p: p in present)
    check('LIMO1 brings up plain limo_base (Twist /cmd_vel)', found['path'],
          '/s/limo_base/launch/limo_base.launch.py')
    found = bp.resolve('driver', bp.driver_candidates('PRO'), lookup, env={},
                       exists=lambda p: p in present)
    check('PRO brings up the ackermann driver', found['path'],
          '/s/limo_base/launch/limo_base_ackerman.launch.py')
    found = bp.resolve('ekf', bp.EKF_PARAMS, lookup, env={}, exists=lambda p: p in present)
    check('the EKF config is found where the class keeps it', found['path'],
          '/s/robot_localization/params/limo_ekf.yaml')


def t_7_the_sim_lidar_profile_matches_the_config():
    for model, name in (('PRO', 'robot.yaml'), ('LIMO1', 'default_LIMO1.yaml')):
        cfg = yaml.safe_load(open(os.path.join(REAL, 'config', name)))['lidar']
        prof = srl.PROFILES[model]
        check('%s sim profile beams match the config' % model,
              prof['beams'], int(cfg['beams']))
        check('%s sim profile angle_min matches' % model,
              round(prof['angle_min'], 5), round(float(cfg['angle_min_rad']), 5))
        check('%s sim profile increment matches' % model,
              round(prof['angle_increment'], 6),
              round(float(cfg['angle_increment_rad']), 6))
        check('%s sim profile rate matches' % model,
              abs(1.0 / prof['scan_time'] - float(cfg['rate_hz'])) < 0.1, True)
        check('%s sim profile range matches' % model,
              (prof['range_min'], prof['range_max']),
              (float(cfg['range_min_m']), float(cfg['range_max_m'])))


def t_8_the_limo1_profile_degrades_a_gazebo_scan():
    prof = srl.PROFILES['LIMO1']
    src_n, src_min, src_inc = 720, -2.0944, 0.0058178
    src = [4.0] * src_n
    want = srl.target_angles(prof['beams'], prof['angle_min'], prof['angle_increment'])
    check('the LIMO1 field of view fits inside the simulated one',
          (want[0] >= src_min, want[-1] <= src_min + src_inc * (src_n - 1)), (True, True))
    blocked = list(range(prof['blocked_from'], prof['blocked_from'] + prof['blocked_count']))
    out = srl.degrade(src, src_min, src_inc, 0.2, 8.0, want,
                      [False] * prof['beams'], blocked,
                      prof['range_min'], prof['range_max'])
    check('the output has the LIMO1 beam count', len(out), prof['beams'])
    check('the chassis beams come back as 0.0', [out[i] for i in blocked], [0.0] * 3)
    kept = [v for i, v in enumerate(out) if i not in blocked]
    check('every other beam carries the range', sorted(set(kept)), [4.0])
    check('the chassis window is the one measured on PRO',
          (round(math.degrees(want[blocked[0]]), 0),
           round(math.degrees(want[blocked[-1]]), 0)), (-57.0, -55.0))
    far = srl.degrade([40.0] * src_n, src_min, src_inc, 0.2, 8.0, want,
                      [False] * prof['beams'], [], prof['range_min'], prof['range_max'])
    check('a return past the simulated range becomes 0.0, as on the car',
          sorted(set(far)), [0.0])


def t_9_the_handover_check_knows_what_each_car_should_look_like():
    def want_for(name, relay):
        cfg = yaml.safe_load(open(os.path.join(REAL, 'config', name)))
        t = cfg['topics']
        return {'scan': t['scan'], 'odom': t['odom'], 'imu': t['imu'],
                'filtered': diaglib.filtered_odom_names(t), 'cmd_vel': t['cmd_vel'],
                'ack_cmd': t['ack_cmd'], 'limo_status': t['limo_status'],
                'lidar': cfg['lidar'], 'relay': relay, 'config_name': name}

    env = {'user': 'robot', 'home': '/home/robot', 'domain': ''}
    status = {'motion_mode': 1, 'control_mode': 1, 'battery_voltage': 11.8}
    one = want_for('default_LIMO1.yaml', False)
    rates = {'/scan': 8.0, '/odom': 50.0, '/imu': 100.0, '/odometry/filtered': 30.0}
    seen = list(rates) + ['/limo_status']
    scan = {'beams': 188, 'angle_min': -1.5708, 'angle_max': 1.5624,
            'angle_increment': 0.0167552, 'range_min': 0.1, 'range_max': 12.0}
    rows = {r[0]: r[1] for r in hc.verdict_rows(env, seen, rates, status, one, 10.0,
                                                'LIMO1', scan, 1)}
    check('a healthy LIMO1 has no FAIL', [k for k, v in rows.items() if v == 'FAIL'], [])
    check('LIMO1 does not ask for the relay topic', '중계 토픽 존재' in rows, False)
    check('LIMO1 reports that no relay is needed', rows['중계'], 'PASS')
    check('the LIMO1 lidar shape passes against its own profile',
          rows['라이다 형상 (LIMO1)'], 'PASS')

    rows = {r[0]: r[1] for r in hc.verdict_rows(env, seen, rates, status, one, 10.0,
                                                'LIMO1', scan, 0)}
    check('nobody subscribing to /cmd_vel is a FAIL', rows['/cmd_vel 수신자'], 'FAIL')

    pro_scan = {'beams': 249, 'angle_min': -1.9199, 'angle_max': 1.9083,
                'angle_increment': 0.015438, 'range_min': 0.01, 'range_max': 64.0}
    rows = {r[0]: r[1] for r in hc.verdict_rows(env, seen, rates, status, one, 10.0,
                                                'LIMO1', pro_scan, 1)}
    check('a PRO lidar on a LIMO1 is a WARN, not a silent pass',
          rows['라이다 형상 (LIMO1)'], 'WARN')

    pro = want_for('robot.yaml', True)
    rows = {r[0]: r[1] for r in hc.verdict_rows(
        env, ['/scan', '/odom'], {'/scan': 10.0, '/odom': 50.0, '/imu': 100.0},
        status, pro, 10.0, 'PRO', pro_scan, 1)}
    check('a missing relay topic on PRO is a FAIL', rows['중계 토픽 존재'], 'FAIL')


def main():
    for fn in (t_1_the_limo1_driver_turns_a_zero_twist_into_a_nan_steering_command,
               t_2_our_stop_never_takes_that_path,
               t_3_the_pro_relay_still_sees_the_stop_as_zero,
               t_4_the_configs_match_the_driver_constants,
               t_5_the_launches_and_checks_pick_the_config_by_model,
               t_6_bringup_picks_the_driver_launch_by_model,
               t_7_the_sim_lidar_profile_matches_the_config,
               t_8_the_limo1_profile_degrades_a_gazebo_scan,
               t_9_the_handover_check_knows_what_each_car_should_look_like):
        print('')
        print('--- %s ---' % fn.__name__)
        fn()
    print('')
    if FAILS:
        print('FAIL (%d): %s' % (len(FAILS), '; '.join(FAILS)))
        return 1
    print('all LIMO1 checks pass')
    return 0


if __name__ == '__main__':
    sys.exit(main())
