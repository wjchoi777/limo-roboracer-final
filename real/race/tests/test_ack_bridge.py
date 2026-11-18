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
import ack_bridge as ab

FAILS = []


def check(name, got, want):
    ok = got == want
    print('%-72s got %-26s want %-26s %s' % (name, got, want, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def close(name, got, want, tol=1e-9):
    try:
        ok = math.isfinite(got) and abs(got - want) <= tol
    except TypeError:
        ok = False
    print('%-72s got %-26s want %-26s %s'
          % (name, round(got, 6) if isinstance(got, float) else got,
             round(want, 6), 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def t_1_conversion_matches_the_class_formula():
    L, M = 0.2, 0.42
    for v, w in ((1.0, 0.5), (0.4, 0.6), (0.25, -0.4), (0.9, 0.0)):
        speed, steer = ab.convert(v, w, L, M)
        close('v=%.2f w=%.2f: speed passes through' % (v, w), speed, v)
        close('v=%.2f w=%.2f: steer = atan(L*w/v)' % (v, w), steer, math.atan(L * w / v))
    close('positive yaw rate steers left (positive angle)', ab.convert(0.5, 0.5, L, M)[1],
          math.atan(0.2))
    check('negative yaw rate steers right (negative angle)',
          ab.convert(0.5, -0.5, L, M)[1] < 0.0, True)
    speed, steer = ab.convert(-0.3, 0.3, L, M)
    close('reverse keeps the commanded curvature', steer, math.atan(L * 0.3 / -0.3))
    close('reverse keeps the commanded speed sign', speed, -0.3)


def t_2_limits_are_enforced():
    L, M, S = 0.2, 0.42, 1.0
    for w in (10.0, 100.0, 1e6):
        speed, steer = ab.convert(0.5, w, L, M, S)
        close('w=%g: steer clamped to the driver limit' % w, steer, M)
    close('w=-100: clamped on the other side', ab.convert(0.5, -100.0, L, M, S)[1], -M)
    close('speed above the cap is clamped', ab.convert(3.0, 0.0, L, M, S)[0], S)
    close('speed below the cap is clamped', ab.convert(-3.0, 0.0, L, M, S)[0], -S)
    close('clamping keeps |steer| at the limit in reverse too',
          ab.convert(-0.5, 100.0, L, M, S)[1], -M)


def t_3_standstill_and_bad_numbers_are_a_stop():
    for v, w in ((0.0, 1.0), (0.0, -5.0), (1e-9, 3.0)):
        check('v=%g w=%g: speed 0 and steer 0' % (v, w), ab.convert(v, w), (0.0, 0.0))
    nan, inf = float('nan'), float('inf')
    for v, w in ((nan, 0.3), (0.3, nan), (inf, 0.3), (0.3, inf), (-inf, -inf), (nan, nan)):
        check('v=%s w=%s: speed 0 and steer 0' % (v, w), ab.convert(v, w), (0.0, 0.0))
    check('a broken wheelbase is a stop, not a divide by zero',
          ab.convert(0.5, 0.5, 0.0, 0.42), (0.0, 0.0))
    check('a broken steering limit is a stop', ab.convert(0.5, 0.5, 0.2, 0.0), (0.0, 0.0))


def t_4_every_zero_command_reaches_the_driver():
    core = ab.BridgeCore(0.2, 0.42, 1.0, 0.3)
    check('estop zero passes through', core.on_input(0.0, 0.0, 10.0), (0.0, 0.0))
    check('a zero with a leftover yaw rate is still a stop',
          core.on_input(0.0, 1.5, 10.02), (0.0, 0.0))
    core.on_input(0.6, 0.4, 10.04)
    check('the last command is kept while input is fresh',
          core.on_timer(10.10)[0] > 0.0, True)
    check('a non-finite command becomes a stop', core.on_input(float('nan'), 0.2, 10.12),
          (0.0, 0.0))
    check('the stop is then what the timer repeats', core.on_timer(10.14), (0.0, 0.0))
    check('non-finite inputs are counted', core.stats()['nonfinite_inputs'], 1)


def t_5_input_timeout_sends_zero():
    core = ab.BridgeCore(0.2, 0.42, 1.0, 0.3)
    check('no input yet: the timer sends zero', core.on_timer(0.0), (0.0, 0.0))
    check('and that start-up wait is not counted as an outage',
          core.stats()['input_timeouts'], 0)
    core.on_input(0.8, 0.0, 1.0)
    check('fresh input is repeated at 0.2 s', core.on_timer(1.2), (0.8, 0.0))
    check('still fresh just inside the timeout', core.on_timer(1.29), (0.8, 0.0))
    check('past the timeout the driver gets zero', core.on_timer(1.35), (0.0, 0.0))
    check('a timeout is counted once', core.stats()['input_timeouts'], 1)
    check('the stop is repeated while input stays away', core.on_timer(2.0), (0.0, 0.0))
    check('one timeout event per outage', core.stats()['input_timeouts'], 1)
    core.on_input(0.5, 0.0, 2.1)
    check('input returning is forwarded again', core.on_timer(2.2), (0.5, 0.0))
    check('and a later outage counts as a second event',
          (core.on_timer(3.0), core.stats()['input_timeouts']), ((0.0, 0.0), 2))


def t_6_shutdown_zero_and_clamp_counter():
    core = ab.BridgeCore(0.2, 0.42, 1.0, 0.3)
    core.on_input(0.9, 0.1, 5.0)
    check('zero() replaces the held command', core.zero(), (0.0, 0.0))
    check('and the timer keeps repeating it', core.on_timer(5.01), (0.0, 0.0))
    core.on_input(0.3, 50.0, 5.02)
    check('a clamped steering request is counted', core.stats()['steer_clamped'], 1)
    core.on_input(0.3, 0.1, 5.04)
    check('an unclamped one is not', core.stats()['steer_clamped'], 1)


def t_7_settings_come_from_robot_yaml():
    path = os.path.join(REAL, 'config', 'robot.yaml')
    with open(path) as fh:
        cfg = yaml.safe_load(fh)
    s = ab.load_settings(path)
    check('cmd topic from config', s['cmd_vel'], cfg['topics']['cmd_vel'])
    check('ack topic from config', s['ack_cmd'], cfg['topics']['ack_cmd'])
    check('ack topic is the real driver topic', s['ack_cmd'], '/limo/ack_cmd')
    check('wheelbase from config', s['wheelbase_m'], cfg['vehicle']['wheelbase_m'])
    check('wheelbase is the driver constant', s['wheelbase_m'], 0.2)
    check('steering limit from config', s['max_steer_rad'],
          cfg['vehicle']['max_central_steer_rad'])
    check('steering limit is the driver constant', s['max_steer_rad'], 0.42)
    check('speed limit from config', s['max_speed_mps'], cfg['limits']['speed_max_mps'])
    check('input timeout from config', s['input_timeout_s'],
          float(cfg['bridge']['input_timeout_s']))
    check('timeout is shorter than the plan stop gate', s['input_timeout_s'] < 1.5, True)
    check('overrides win', ab.load_settings(path, {'ack_cmd': '/x'})['ack_cmd'], '/x')


def t_8_curvature_limits_agree_with_the_steering_limit():
    with open(os.path.join(REAL, 'config', 'robot.yaml')) as fh:
        cfg = yaml.safe_load(fh)
    veh = cfg['vehicle']
    L = float(veh['wheelbase_m'])
    steer = float(veh['max_central_steer_rad'])
    close('kappa_max_theoretical = tan(0.42)/0.2', float(veh['kappa_max_theoretical']),
          math.tan(steer) / L, 5e-4)
    ctl = cfg['race']['control']
    check('control kappa_max stays inside the driver limit',
          float(ctl['kappa_max']) <= float(veh['kappa_max_theoretical']) + 1e-9, True)
    check('path kappa cap stays inside the control limit',
          float(cfg['limits']['path_kappa_max']) <= float(ctl['kappa_max']) + 1e-9, True)
    for v, kappa in ((1.0, float(ctl['kappa_max'])), (0.3, float(ctl['kappa_max']))):
        steer_out = ab.convert(v, kappa * v, L, steer)[1]
        check('kappa_max at %.1f m/s is reachable without clamping' % v,
              abs(steer_out) < steer - 1e-6, True)


def main():
    for fn in (t_1_conversion_matches_the_class_formula,
               t_2_limits_are_enforced,
               t_3_standstill_and_bad_numbers_are_a_stop,
               t_4_every_zero_command_reaches_the_driver,
               t_5_input_timeout_sends_zero,
               t_6_shutdown_zero_and_clamp_counter,
               t_7_settings_come_from_robot_yaml,
               t_8_curvature_limits_agree_with_the_steering_limit):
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
