#!/usr/bin/env python3
import json
import math
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import diaglib
import ackermann_test as at

import rclpy


def finish_verdict(report, missing, warnings):
    report.pop('fails', None)
    fails = []
    if report.get('error'):
        fails.append('error: %s' % report['error'])
    if report.get('aborted'):
        fails.append('aborted: %s' % report['aborted'])
    required_missing = [e['name'] for e in missing
                        if not (e['name'].startswith('filtered odometry')
                                or e['name'] in ('/odom/filtered', '/odometry/filtered'))
                        and e['name'] not in report.get('resolved_inputs', [])]
    if required_missing:
        fails.append('missing required input: %s' % ', '.join(required_missing))
    if report.get('refused'):
        fails.append('refused before measuring: %s' % report['refused'])
    measured = [k for k in ('straight', 'kappa') if report.get(k) is not None]
    if not measured:
        fails.append('no measurement completed')
    if fails:
        report['fails'] = fails
        report['verdict'] = 'FAIL' if report.get('error') else 'INCOMPLETE'
    else:
        report['verdict'] = 'OK' if not warnings else '%d WARNING(S)' % len(warnings)
    return report


def main():
    ap = diaglib.base_parser('ten-minute sanity check of the four numbers the race node trusts')
    ap.add_argument('--max-speed', type=float, default=None,
                    help='raise the diagnostic speed cap (default from config, 0.3 m/s)')
    ap.add_argument('--force-mode', action='store_true',
                    help='start even when /limo_status does not report Ackermann')
    ap.add_argument('--stand', action='store_true',
                    help='wheels off the ground: skip the stopping-distance check')
    args = ap.parse_args()
    args.floor = not args.stand
    args.fast = False

    session = diaglib.Session(args, 'quick_calib', drives=True)
    cfg = session.cfg
    warn = cfg.get('calib_warn', {})
    lim = cfg.get('limits', {})
    d = cfg.get('diag', {})
    if args.max_speed is None:
        args.max_speed = float(d.get('speed_max_mps', 0.3))

    v_str = float(warn.get('straight_test_speed', 0.2))
    v_stop = float(warn.get('stop_test_speed', 0.3))
    kappa_ref = float(lim.get('path_kappa_max', 1.40))
    v_sweep = min(v_str, args.max_speed)

    print('thresholds from config: |yaw rate| <= %.3f rad/s at v=%.2f, realized kappa >= %.0f%% '
          'of %.2f 1/m, left/right spread <= %.0f%%, speed ratio %.2f..%.2f, '
          'stop distance <= %.2f m at v=%.2f'
          % (float(warn.get('straight_yaw_rate_max', 0.05)), v_str,
             100 * float(warn.get('kappa_realized_min_ratio', 0.85)), kappa_ref,
             100 * float(warn.get('kappa_lr_diff_max_ratio', 0.15)),
             float(warn.get('speed_ratio_min', 0.9)), float(warn.get('speed_ratio_max', 1.1)),
             float(warn.get('stop_distance_max_m', 0.15)), v_stop))

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    rig = at.Rig(session)
    T = at.Tester(session, rig, args)
    report = {
        'model': session.model, 'hostname': session.host, 'config': session.cfg_path,
        'date': time.strftime('%Y-%m-%dT%H:%M:%S'), 'sim': session.sim,
        'speed_cap': args.max_speed, 'thresholds': warn,
        'kappa_reference': kappa_ref,
    }
    warnings = []

    received_signal=[None]
    def panic(signum, frame):
        rig.stopping=True
        if received_signal[0] is None:
            received_signal[0]=signum
            raise at.Abort('signal %d' % signum)
    signal.signal(signal.SIGINT, panic)
    signal.signal(signal.SIGTERM, panic)

    try:
        rig.spin(1.0)
        if not rig.wait_for('/odom', lambda: rig.odom, 10.0):
            raise at.Abort('no odometry; refusing diagnostic motion')
        original_imu_topic = rig.imu_topic
        if not rig.wait_for(rig.imu_topic, lambda: rig.imu, 5.0):
            alt = rig.resolve_imu()
            if alt:
                report['imu_topic_substituted'] = alt
                if rig.imu is not None:
                    report['resolved_inputs'] = [original_imu_topic]
        report['imu_topic'] = rig.imu_topic
        if rig.odom_filtered is None:
            session.note_missing('filtered odometry (%s)'
                                 % ', '.join(rig.filtered_topics),
                                 'no message in the startup window')

        want_mode = cfg.get('limo_status', {}).get('ackermann_motion_mode', 1)
        mode_val = getattr(rig.status, 'motion_mode', None) if rig.status is not None else None
        report['motion_mode'] = mode_val
        if session.sim:
            print('sim mode: skipping the motion_mode check')
        elif rig.status is None:
            session.note_missing('/limo_status', 'cannot confirm Ackermann mode')
            if not args.force_mode:
                report['refused'] = 'no /limo_status'
                raise at.Abort('no /limo_status')
        elif mode_val != want_mode:
            if not args.force_mode:
                report['refused'] = 'motion_mode=%s' % mode_val
                raise at.Abort('motion_mode %s is not Ackermann (%s)' % (mode_val, want_mode))

        if not session.confirm('quick_calib: 4 short runs inside 2 m x 2 m'):
            raise at.Abort('operator stopped before the first run')

        straight = at.test_straight(T, [v_str])[0]
        report['straight'] = straight
        yaw_rate = straight.get('yaw_rate_odom_mean')
        ratio = straight.get('tracking_ratio')
        lim_yaw = float(warn.get('straight_yaw_rate_max', 0.05))
        if yaw_rate is None or yaw_rate != yaw_rate:
            warnings.append('straight yaw rate could not be measured (no /odom twist)')
        elif abs(yaw_rate) > lim_yaw:
            warnings.append('straight pull: |yaw rate| %.4f rad/s at v=%.2f exceeds %.3f'
                            % (abs(yaw_rate), v_str, lim_yaw))
        r_lo = float(warn.get('speed_ratio_min', 0.9))
        r_hi = float(warn.get('speed_ratio_max', 1.1))
        if ratio is None or ratio != ratio:
            warnings.append('speed tracking ratio could not be measured')
        elif not (r_lo <= ratio <= r_hi):
            warnings.append('speed tracking ratio %.3f outside %.2f..%.2f'
                            % (ratio, r_lo, r_hi))

        kappa = {}
        for sign, side in ((1.0, 'left'), (-1.0, 'right')):
            T.step_gate('max curvature %s at v=%.2f kappa_cmd=%.2f - re-centre the robot'
                        % (side, v_sweep, kappa_ref))
            run = T.drive('calib_kappa_%s' % side, v_sweep, sign * kappa_ref * v_sweep,
                          limit_distance=False)
            rows = run['rows']
            v_meas = diaglib.mean(at.seg(rows, 0.5, 1.0, 'odom_v'))
            w_odom = diaglib.mean(at.seg(rows, 0.5, 1.0, 'odom_w'))
            w_imu = diaglib.mean(at.seg(rows, 0.5, 1.0, 'imu_gyro_z'))
            ok = at.speed_is_trustworthy(v_meas, v_sweep, T.v_valid_fraction)
            k_odom = abs(w_odom / v_meas) if ok else float('nan')
            k_imu = abs(w_imu / v_meas) if ok else float('nan')
            kappa[side] = {'v_odom': v_meas, 'yaw_rate_odom': w_odom, 'yaw_rate_imu': w_imu,
                           'kappa_odom': k_odom, 'kappa_imu': k_imu,
                           'speed_trustworthy': ok,
                           'ratio_to_reference': (k_odom / kappa_ref) if kappa_ref else None,
                           'stop_reason': run['stop_reason']}
            if not ok:
                kappa[side]['invalid_reason'] = (
                    'v_odom %s is under %.0f%% of the commanded %.2f m/s'
                    % (diaglib.fmt(v_meas), 100 * T.v_valid_fraction, v_sweep))
                print('    %s: DISCARDED, %s' % (side, kappa[side]['invalid_reason']))
            else:
                print('    %s: kappa_odom=%s kappa_imu=%s (%s of the %.2f reference)'
                      % (side, diaglib.fmt(k_odom), diaglib.fmt(k_imu),
                         diaglib.fmt(kappa[side]['ratio_to_reference']), kappa_ref))
        report['kappa'] = kappa
        min_ratio = float(warn.get('kappa_realized_min_ratio', 0.85))
        for side, v in kappa.items():
            k = v['kappa_odom']
            if not v.get('speed_trustworthy'):
                warnings.append('%s max curvature not measurable: %s - re-run with the '
                                'robot free to move' % (side, v.get('invalid_reason')))
            elif k != k:
                warnings.append('%s max curvature could not be measured' % side)
            elif k < kappa_ref * min_ratio:
                warnings.append('%s max realized curvature %.3f 1/m is under %.0f%% of the '
                                '%.2f 1/m reference' % (side, k, 100 * min_ratio, kappa_ref))
        trust = {s: v for s, v in kappa.items() if v.get('speed_trustworthy')}
        kl = trust.get('left', {}).get('kappa_odom', float('nan'))
        kr = trust.get('right', {}).get('kappa_odom', float('nan'))
        if kl == kl and kr == kr and (kl + kr) > 1e-6:
            spread = abs(kl - kr) / (0.5 * (kl + kr))
            report['kappa_lr_diff_ratio'] = spread
            lim_lr = float(warn.get('kappa_lr_diff_max_ratio', 0.15))
            if spread > lim_lr:
                warnings.append('left/right max curvature differ by %.1f%% (left %.3f, '
                                'right %.3f), over the %.0f%% limit'
                                % (100 * spread, kl, kr, 100 * lim_lr))

        if args.stand:
            report['stop_distance'] = {'status': 'skipped on a stand'}
        elif v_stop > args.max_speed + 1e-9:
            report['stop_distance'] = {
                'status': 'skipped, v=%.2f is above the %.2f m/s cap - pass --max-speed %.2f'
                          % (v_stop, args.max_speed, v_stop)}
            warnings.append(report['stop_distance']['status'])
        else:
            stop = at.test_stop_distance(T, [v_stop])[0]
            report['stop_distance'] = stop
            sd = stop.get('stop_distance_m')
            lim_sd = float(warn.get('stop_distance_max_m', 0.15))
            if not stop.get('speed_trustworthy'):
                warnings.append('stopping distance not measurable: %s'
                                % stop.get('invalid_reason'))
            elif sd is None or sd != sd:
                warnings.append('stopping distance could not be measured')
            elif sd > lim_sd:
                warnings.append('stopping distance %.3f m at v=%.2f exceeds %.2f m'
                                % (sd, v_stop, lim_sd))
    except at.Abort as exc:
        print('ABORTED: %s' % exc)
        report['aborted'] = str(exc)
    except Exception as exc:
        print('ERROR: %s: %s' % (type(exc).__name__, exc))
        report['error'] = '%s: %s' % (type(exc).__name__, exc)
    finally:
        try:
            rig.halt(10)
        except Exception:
            pass
        report['early_stops'] = T.aborts
        report['missing'] = session.missing
        report['elapsed_s'] = session.elapsed()
        try:
            rig.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()

    report['warnings'] = warnings
    finish_verdict(report, session.missing, warnings)
    at.write_csv(session, T.rows)
    os.replace(session.path('ackermann_raw.csv'), session.path('quick_calib_raw.csv'))
    with open(session.path('quick_calib.json'), 'w') as fh:
        json.dump(report, fh, indent=2, default=str)
    write_md(session, report)

    print('')
    print('verdict: %s' % report['verdict'])
    for f in report.get('fails', []):
        print('  FAIL: %s' % f)
    for w in warnings:
        print('  WARNING: %s' % w)
    print('nothing was applied to the config - these are warnings only')
    print('wrote %s' % session.logdir)
    if report.get('fails'):
        print('this run did not produce usable calibration; do not drive on it')
        return 2
    return 0


def write_md(session, r):
    f = diaglib.fmt
    L = []
    L.append('# quick_calib - %s @ %s' % (r['model'], r['hostname']))
    L.append('')
    L.append('- date: %s' % r['date'])
    L.append('- config: `%s` (reference kappa %s 1/m)'
             % (r['config'], f(r.get('kappa_reference'), 2)))
    L.append('- sim mode: %s, speed cap %.2f m/s, elapsed %s s'
             % (r['sim'], r['speed_cap'], f(r.get('elapsed_s'), 1)))
    L.append('- verdict: **%s**' % r.get('verdict'))
    if r.get('refused'):
        L.append('- **refused to drive**: %s' % r['refused'])
    if r.get('aborted'):
        L.append('- **aborted**: %s' % r['aborted'])
    if r.get('error'):
        L.append('- **error**: %s' % r['error'])
    L.append('')
    L.append('## warnings')
    L.append('')
    if r.get('warnings'):
        for w in r['warnings']:
            L.append('- **%s**' % w)
    else:
        L.append('- none, every measured value is inside the config thresholds')
    L.append('')
    L.append('No value here is written back to the config. Edit '
             '`real/config/default_<model>.yaml` by hand if a number is genuinely different.')
    L.append('')
    s = r.get('straight') or {}
    L.append('## straight pull and speed tracking')
    L.append('')
    L.append('- v_cmd %s -> v_odom %s m/s, ratio %s'
             % (f(s.get('v_cmd'), 2), f(s.get('v_odom_mean')), f(s.get('tracking_ratio'))))
    L.append('- yaw rate while going straight: odom %s rad/s, gyro z %s rad/s'
             % (f(s.get('yaw_rate_odom_mean'), 4), f(s.get('gyro_z_mean'), 4)))
    L.append('- odom distance %s m, yaw change %s rad'
             % (f(s.get('odom_distance_m')), f(s.get('odom_yaw_change_rad'), 4)))
    L.append('')
    L.append('## max realized curvature')
    L.append('')
    L.append('| side | v_odom | yaw rate odom | yaw rate imu | kappa_odom | kappa_imu | vs reference |')
    L.append('|---|---|---|---|---|---|---|')
    for side in ('left', 'right'):
        k = (r.get('kappa') or {}).get(side)
        if not k:
            continue
        L.append('| %s | %s | %s | %s | %s | %s | %s |'
                 % (side, f(k.get('v_odom')), f(k.get('yaw_rate_odom'), 4),
                    f(k.get('yaw_rate_imu'), 4), f(k.get('kappa_odom')),
                    f(k.get('kappa_imu')),
                    f(k.get('ratio_to_reference')) if k.get('speed_trustworthy')
                    else 'discarded'))
    L.append('')
    if r.get('kappa_lr_diff_ratio') is not None:
        L.append('- left/right spread: %s' % f(r['kappa_lr_diff_ratio']))
        L.append('')
    sd = r.get('stop_distance') or {}
    L.append('## stopping distance')
    L.append('')
    if sd.get('status'):
        L.append('- %s' % sd['status'])
    else:
        L.append('- v_cmd %s, v before the zero command %s m/s'
                 % (f(sd.get('v_cmd'), 2), f(sd.get('v_before_stop'))))
        L.append('- path length after the zero command %s m (straight-line %s m), '
                 'time to still %s s'
                 % (f(sd.get('stop_distance_m')), f(sd.get('stop_distance_straight_m')),
                    f(sd.get('time_to_still_s'))))
    L.append('')
    if r.get('missing'):
        L.append('## missing')
        L.append('')
        for m in r['missing']:
            L.append('- **missing** `%s` - %s' % (m['name'], m['why']))
        L.append('')
    if r.get('early_stops'):
        L.append('## runs stopped early by a space limit')
        L.append('')
        for a in r['early_stops']:
            L.append('- `%s`: %s' % (a['test'], a['reason']))
        L.append('')
    L.append('Raw samples: `quick_calib_raw.csv`. Full numbers: `quick_calib.json`.')
    L.append('')
    with open(session.path('quick_calib.md'), 'w') as fh:
        fh.write('\n'.join(L))


if __name__ == '__main__':
    sys.exit(main())
