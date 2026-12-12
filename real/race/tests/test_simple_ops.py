#!/usr/bin/env python3
import importlib.util
import os
import re
import sys
import types

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REAL = os.path.dirname(RACE)
REPO = os.path.dirname(REAL)
sys.path.insert(0, RACE)
sys.path.insert(0, os.path.join(REAL, 'diag'))
sys.path.insert(0, os.path.join(REAL, 'launch'))
sys.path.insert(0, os.path.join(RACE, 'tools'))
import race_node_real as rn
import diaglib
import limo_ops as lo

FAILS = []


def check(name, got, want):
    ok = got == want
    print('%-72s got %-26s want %-26s %s' % (name, got, want, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def load_ops():
    spec = importlib.util.spec_from_file_location(
        'race_ops', os.path.join(RACE, 'tools', 'race_ops.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def t_1_repose_is_refused_while_driving():
    ops = load_ops()
    allowed, why = ops.repose_allowed({'state': 'run', 'started': '1', 'estop': '0'})
    check('driving: repose refused', allowed, False)
    check('driving: the reason names the estop word', 'stop' in why, True)
    allowed, _ = ops.repose_allowed({'state': 'estop', 'started': '0', 'estop': '1'})
    check('estop engaged: repose allowed', allowed, True)
    allowed, _ = ops.repose_allowed({'state': 'wait', 'started': '0', 'estop': '0'})
    check('waiting for go: repose allowed', allowed, True)
    allowed, _ = ops.repose_allowed({})
    check('no state yet: repose refused', allowed, False)
    allowed, _ = ops.repose_allowed({'state': 'rejoin', 'started': '1', 'estop': '0'})
    check('stopped but armed: repose refused', allowed, False)


def t_2_state_names_cover_every_node_state():
    ops = load_ops()
    src = open(os.path.join(RACE, 'race_node_real.py')).read()
    states = set(re.findall(r"self\.state *= *'([a-z_]+)'", src))
    states |= set(re.findall(r"self\.state *= *'([a-z_]+)' if .* else '([a-z_]+)'", src)[0]
                  if re.findall(r"self\.state *= *'([a-z_]+)' if .* else '([a-z_]+)'", src) else [])
    check('the node publishes at least 8 states', len(states) >= 8, True)
    for key in sorted(states):
        check('state %-24s has a plain-words name' % key, key in ops.STATE_KR, True)
    for key in ('localization_untrusted', 'run'):
        check('state %-24s has a plain-words name' % key, key in ops.STATE_KR, True)


def t_3_localization_gate_needs_updates_and_a_hold():
    sck = {'cov_xy_max': 0.25, 'cov_yaw_max': 0.20, 'cov_along_max': 0.60,
           'converge_updates': 3, 'converge_hold_s': 1.5}

    def node(cov, count, since=None):
        n = types.SimpleNamespace(sck=sck, amcl_count=count, _converge_since=since)
        n.localization_cov = lambda: cov
        return n

    n = node(None, 0)
    check('no covariance: not converged', rn.RaceNodeReal.localization_converged(n, 100.0)[0], False)
    n = node((0.01, 0.01, 0.01), 1)
    check('one update only: not converged', rn.RaceNodeReal.localization_converged(n, 100.0)[0], False)
    n = node((0.0, 0.0, 0.0), 5)
    check('an all-zero covariance is the seed, not convergence',
          rn.RaceNodeReal.localization_converged(n, 100.0)[0], False)
    n = node((0.01, 0.01, 0.01), 5)
    check('fresh pass starts the hold', rn.RaceNodeReal.localization_converged(n, 100.0)[0], False)
    check('hold started', n._converge_since, 100.0)
    check('still inside the hold', rn.RaceNodeReal.localization_converged(n, 101.0)[0], False)
    check('converged after the hold', rn.RaceNodeReal.localization_converged(n, 101.6)[0], True)
    # With no path to rotate into, the gate reads xx as along and yy as across.
    n = node((0.01, 0.5, 0.01), 5, since=100.0)
    check('covariance across the path over the limit: not converged',
          rn.RaceNodeReal.localization_converged(n, 102.0)[0], False)
    check('covariance over the limit clears the hold', n._converge_since, None)
    n = node((0.5, 0.01, 0.01), 5, since=100.0)
    check('covariance along the path within its own limit: still converged',
          rn.RaceNodeReal.localization_converged(n, 102.0)[0], True)
    n = node((0.8, 0.01, 0.01), 5, since=100.0)
    check('covariance along the path over its limit: not converged',
          rn.RaceNodeReal.localization_converged(n, 102.0)[0], False)
    n = node((0.01, 0.01, 0.9), 5, since=100.0)
    check('yaw covariance over the limit: not converged',
          rn.RaceNodeReal.localization_converged(n, 102.0)[0], False)


def t_4_exam_log_keeps_the_core_columns():
    check('slim columns are a subset of the full set',
          [c for c in rn.SLIM_COLS if c not in rn.CSV_COLS], [])
    for col in ('t', 'lap', 'state', 'stop_reasons', 'v_cmd', 'v_meas', 'lat_err',
                'plan_age', 'map_x', 'map_y'):
        check('exam log keeps %-14s' % col, col in rn.SLIM_COLS, True)
    check('exam log period is 0.5 s', rn.SLIM_PERIOD_S, 0.5)


def t_5_the_two_model_configs_differ_only_where_the_cars_differ():
    a = yaml.safe_load(open(os.path.join(REAL, 'config', 'robot.yaml')))
    b = yaml.safe_load(open(os.path.join(REAL, 'config', 'default_LIMO1.yaml')))
    allowed = {'.model', '.description', '.bridge.enable',
               '.vehicle.max_inner_steer_rad', '.vehicle.max_central_steer_rad',
               '.vehicle.kappa_max_theoretical'}
    diff = []

    def compare(x, y, path=''):
        if isinstance(x, dict) and isinstance(y, dict):
            for k in sorted(set(x) | set(y)):
                if k not in x or k not in y:
                    diff.append(path + '.' + str(k))
                else:
                    compare(x[k], y[k], path + '.' + str(k))
        elif x != y:
            diff.append(path)

    compare(a, b)
    lidar = [d for d in diff if d.startswith('.lidar.')]
    check('the lidar block differs for every measured field', len(lidar) >= 5, True)
    check('nothing else differs outside the per-car values',
          sorted(d for d in diff if d not in allowed and not d.startswith('.lidar.')), [])
    check('PRO needs the relay and LIMO1 does not',
          (a['bridge']['enable'], b['bridge']['enable']), (True, False))
    check('both configs pass the safety-key validation',
          (diaglib.validate_safety_keys(a)[0], diaglib.validate_safety_keys(b)[0]),
          (True, True))
    check('the unified mode is the only mode left',
          sorted(a['race']['modes']), ['unified'])
    check('and it drives on frenet at 1.0 m/s',
          a['race']['modes']['unified'],
          {'planner': 'frenet', 'speed_max': 1.0, 'a_lat_max': 1.4})
    check('light stages 1-2 are still the shipped defaults',
          [b['race']['obstacles']['range_m'], b['race']['obstacles']['cell_m'],
           b['race']['obstacles']['max_cells'], b['race']['obs2']['cluster_min_points'],
           b['race']['obs2']['align']['fine_steps'],
           b['race']['obs2']['range_from_speed']['max_m']],
          [3.0, 0.07, 90, 4, 2, 3.0])
    check('the aligner search covers a corridor around 1 m on both cars',
          [[c['race']['obs2']['align'][k] for k in ('trans_range_m', 'coarse_trans_m',
                                                    'rot_range_rad', 'coarse_rot_rad')]
           for c in (a, b)],
          [[0.20, 0.10, 0.18, 0.06]] * 2)
    check('the aligner grid stays within 2x the old cost',
          round((2 * 0.20 / 0.10 + 1) ** 2 * (2 * 0.18 / 0.06 + 1)
                / ((2 * 0.15 / 0.07 + 1) ** 2 * (2 * 0.0873 / 0.0436 + 1)), 1) <= 2.0,
          True)


def t_6_launch_helpers():
    check('the repository is found from the launch directory', lo.find_repo(), REPO)
    check('the one config file is robot.yaml', os.path.basename(lo.config_path(REPO)), 'robot.yaml')
    check('the LIMO1 config is picked by model',
          os.path.basename(lo.config_path(REPO, 'LIMO1')), 'default_LIMO1.yaml')
    check('no model flag in the common arguments',
          lo.common_args('/c.yaml', 'track', True),
          ['--config', '/c.yaml', '--map-name', 'track', '--sim'])
    check('the real-car arguments carry no --sim or --yes',
          lo.common_args('/c.yaml', 'track', False),
          ['--config', '/c.yaml', '--map-name', 'track'])
    for value, want in (('true', True), ('TRUE', True), ('1', True), ('yes', True),
                        ('false', False), ('', False), ('0', False)):
        check('truthy(%-6s)' % repr(value), lo.truthy(value), want)


def t_7_pending_go_waits_for_convergence():
    src = open(os.path.join(RACE, 'race_node_real.py')).read()
    check('a go that arrives before convergence is latched', 'self.go_pending = True' in src, True)
    check('the latched go starts the run after the self check',
          'elif self.go_pending and not self.estop:' in src, True)
    check('an estop still blocks the latched go',
          'elif not self.initialized and not self.estop and not self.halted:' in src, True)
    check('the self check waits for localization first',
          'if not self.wait_for_localization(now):' in src, True)


def main():
    for fn in (t_1_repose_is_refused_while_driving,
               t_2_state_names_cover_every_node_state,
               t_3_localization_gate_needs_updates_and_a_hold,
               t_4_exam_log_keeps_the_core_columns,
               t_5_the_two_model_configs_differ_only_where_the_cars_differ,
               t_6_launch_helpers,
               t_7_pending_go_waits_for_convergence):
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
