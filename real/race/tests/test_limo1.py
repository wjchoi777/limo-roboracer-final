#!/usr/bin/env python3
import math
import os
import re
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
import limo_ops as lo
import race_node_real as rn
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
    check('the diagnostics library picks the same files',
          (os.path.basename(diaglib.config_for('PRO')),
           os.path.basename(diaglib.config_for('LIMO1'))),
          ('robot.yaml', 'default_LIMO1.yaml'))
    check('an unknown model falls back to the PRO config',
          os.path.basename(diaglib.config_for('nonsense')), 'robot.yaml')
    check('a model that cannot be detected refuses to drive',
          diaglib.model_refusal('SIM', '', False) is not None, True)
    check('and says what to pass instead',
          '--model PRO' in (diaglib.model_refusal('SIM', '', False) or ''), True)
    check('a --sim run is not refused',
          diaglib.model_refusal('SIM', '', True), None)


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
    out, far = srl.degrade(src, src_min, src_inc, 0.2, 8.0, want,
                           [False] * prof['beams'], blocked,
                           prof['range_min'], prof['range_max'])
    check('the output has the LIMO1 beam count', len(out), prof['beams'])
    check('and a reach mask of the same length', len(far), prof['beams'])
    check('a 4 m return is inside the simulated reach', int(far.sum()), 0)
    check('the chassis beams come back as 0.0', [out[i] for i in blocked], [0.0] * 3)
    kept = [v for i, v in enumerate(out) if i not in blocked]
    check('every other beam carries the range', sorted(set(kept)), [4.0])
    check('the chassis window is the one measured on PRO',
          (round(math.degrees(want[blocked[0]]), 0),
           round(math.degrees(want[blocked[-1]]), 0)), (-57.0, -55.0))
    over, over_far = srl.degrade([40.0] * src_n, src_min, src_inc, 0.2, 8.0, want,
                                 [False] * prof['beams'], [],
                                 prof['range_min'], prof['range_max'])
    check('a return past the simulated range becomes 0.0, as on the car',
          sorted(set(over.tolist())), [0.0])
    check('and every such beam is marked out of reach',
          int(over_far.sum()), prof['beams'])


def t_9_the_race_node_checks_the_car_itself():
    for model, name in (('PRO', 'robot.yaml'), ('LIMO1', 'default_LIMO1.yaml')):
        cfg = yaml.safe_load(open(os.path.join(REAL, 'config', name)))
        exp = cfg['lidar']
        hz = float(exp['rate_hz'])
        check('%s own lidar passes its own profile' % model,
              rn.lidar_mismatch(exp['beams'], exp['angle_min_rad'], hz, exp), [])
        check('%s a different beam count is reported' % model,
              len(rn.lidar_mismatch(exp['beams'] + 60, exp['angle_min_rad'], hz, exp)), 1)
        check('%s a different field of view is reported' % model,
              len(rn.lidar_mismatch(exp['beams'], exp['angle_min_rad'] + 0.35, hz, exp)), 1)
        check('%s a slow scan is reported' % model,
              len(rn.lidar_mismatch(exp['beams'], exp['angle_min_rad'], hz * 0.5, exp)), 1)
        check('%s two beams of jitter are tolerated' % model,
              rn.lidar_mismatch(exp['beams'] + 2, exp['angle_min_rad'], hz, exp), [])
        check('%s expects control_mode 1' % model,
              cfg['limo_status']['command_control_mode'], 1)
        check('%s expects Ackermann motion_mode 1' % model,
              cfg['limo_status']['ackermann_motion_mode'], 1)
    pro = yaml.safe_load(open(os.path.join(REAL, 'config', 'robot.yaml')))['lidar']
    one = yaml.safe_load(open(os.path.join(REAL, 'config',
                                           'default_LIMO1.yaml')))['lidar']
    check('a PRO lidar on a LIMO1 does not pass silently',
          len(rn.lidar_mismatch(pro['beams'], pro['angle_min_rad'],
                                pro['rate_hz'], one)) >= 2, True)
    check('and a LIMO1 lidar on a PRO does not either',
          len(rn.lidar_mismatch(one['beams'], one['angle_min_rad'],
                                one['rate_hz'], pro)) >= 2, True)


def t_10_the_limo1_urdf_has_no_depth_camera():
    repo_first = bp.urdf_first('LIMO1', REPO)
    check('LIMO1 bringup looks at a repository xacro first', len(repo_first), 1)
    xacro = repo_first[0]
    check('and that file is in the clone', os.path.isfile(xacro), True)
    text = open(xacro).read()
    check('it never calls the macro the class xacro is missing',
          'limo_depth_camera' in text, False)
    used = sorted(set(re.findall(r'<xacro:(limo_[a-z_]+)', text)))
    check('it only uses macros limo_xacro/limo_steering_hinge define',
          used, ['limo_imu', 'limo_laser', 'limo_left_steering_hinge',
                 'limo_right_steering_hinge'])
    cfg = yaml.safe_load(open(os.path.join(REAL, 'config', 'default_LIMO1.yaml')))
    body = cfg['body']
    origin = re.search(r'limo_laser[^>]*>\s*<origin xyz="([^"]+)"', text).group(1).split()
    check('the laser joint matches lidar_x_m', float(origin[0]), float(body['lidar_x_m']))
    check('the laser joint matches lidar_z_m', float(origin[2]), float(body['lidar_z_m']))
    check('PRO keeps the class URDF', bp.urdf_first('PRO', REPO), ())
    found = bp.resolve('urdf', bp.URDF_XACRO, lambda pkg: '/nonexistent',
                       env={}, first=repo_first)
    check('resolve returns the repository file', found['path'], xacro)
    check('and marks where it came from', found['source'], 'repo')
    missing = bp.resolve('urdf', bp.URDF_XACRO, lambda pkg: '/nonexistent', env={},
                         first=(os.path.join(REPO, 'real', 'launch', 'urdf', 'nope.xacro'),))
    check('a missing file still falls through to the search', missing['path'], None)
    launch = open(os.path.join(REAL, 'launch', 'bringup.launch.py')).read()
    check('a xacro failure falls back to the static TF instead of refusing',
          'static TF' in launch and 'bp.static_tf_args(cfg)' in launch, True)


def main():
    for fn in (t_1_the_limo1_driver_turns_a_zero_twist_into_a_nan_steering_command,
               t_2_our_stop_never_takes_that_path,
               t_3_the_pro_relay_still_sees_the_stop_as_zero,
               t_4_the_configs_match_the_driver_constants,
               t_5_the_launches_and_checks_pick_the_config_by_model,
               t_6_bringup_picks_the_driver_launch_by_model,
               t_7_the_sim_lidar_profile_matches_the_config,
               t_8_the_limo1_profile_degrades_a_gazebo_scan,
               t_9_the_race_node_checks_the_car_itself,
               t_10_the_limo1_urdf_has_no_depth_camera):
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
