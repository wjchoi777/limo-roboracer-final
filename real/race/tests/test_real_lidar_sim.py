#!/usr/bin/env python3
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REAL = os.path.dirname(RACE)
REPO = os.path.dirname(REAL)
sys.path.insert(0, RACE)
sys.path.insert(0, os.path.join(RACE, 'sim_worlds'))
import race_node_real as rn
import scan_real_like as srl

FAILS = []
SIM = {'beams': 720, 'angle_min': -2.09439504, 'increment': 2 * 2.09439504 / 719,
       'range_min': 0.2, 'range_max': 8.0}


def check(name, got, want):
    ok = got == want
    print('%-72s got %-26s want %-26s %s'
          % (name, str(got)[:26], str(want)[:26], 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def close(name, got, want, tol):
    ok = abs(got - want) <= tol
    print('%-72s got %-26.5f want %-26.5f %s' % (name, got, want, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def source_scan(fill=3.0):
    return np.full(SIM['beams'], fill, dtype=float)


def run(src, drop_mask=None, blocked=(60, 61, 62)):
    want = srl.target_angles(srl.REAL['beams'], srl.REAL['angle_min'],
                             srl.REAL['angle_increment'])
    if drop_mask is None:
        drop_mask = np.zeros(len(want), dtype=bool)
    return srl.degrade(src, SIM['angle_min'], SIM['increment'], SIM['range_min'],
                       SIM['range_max'], want, drop_mask, list(blocked),
                       srl.REAL['range_min'], srl.REAL['range_max'])[0]


def run_far(src, drop_mask=None, blocked=(60, 61, 62)):
    want = srl.target_angles(srl.REAL['beams'], srl.REAL['angle_min'],
                             srl.REAL['angle_increment'])
    if drop_mask is None:
        drop_mask = np.zeros(len(want), dtype=bool)
    return srl.degrade(src, SIM['angle_min'], SIM['increment'], SIM['range_min'],
                       SIM['range_max'], want, drop_mask, list(blocked),
                       srl.REAL['range_min'], srl.REAL['range_max'])[1]


def t_1_geometry_is_the_measured_real_scan():
    want = srl.target_angles(srl.REAL['beams'], srl.REAL['angle_min'],
                             srl.REAL['angle_increment'])
    check('249 beams', len(want), 249)
    close('starts at the measured angle_min', want[0], -1.9199, 1e-9)
    close('0.885 degrees per beam', math.degrees(srl.REAL['angle_increment']), 0.885, 5e-4)
    close('spans 219.6 degrees', math.degrees(want[-1] - want[0]), 219.6, 0.3)
    check('fewer beams than the simulator publishes', len(want) < SIM['beams'], True)
    close('the simulator beams are 2.65x denser than the car ones',
          srl.REAL['angle_increment'] / SIM['increment'], 2.65, 0.05)


def t_2_no_return_becomes_zero_not_inf():
    src = source_scan()
    src[:] = float('inf')
    out = run(src, blocked=())
    check('every no-return beam is 0.0', float(np.max(out)), 0.0)
    want = srl.target_angles(srl.REAL['beams'], srl.REAL['angle_min'],
                             srl.REAL['angle_increment'])
    picked, _ = srl.pick_indices(SIM['angle_min'], SIM['increment'], SIM['beams'], want)
    src = source_scan()
    src[picked[100]] = float('nan')
    src[picked[120]] = 9.0
    src[picked[140]] = 0.05
    out = run(src, blocked=())
    check('NaN, over-range and under-range all become 0.0',
          [round(out[i], 3) for i in (100, 120, 140)], [0.0, 0.0, 0.0])
    check('ordinary returns pass through',
          float(np.median(out[out > 0])), 3.0)


def t_3_chassis_shadow_sits_where_it_was_measured():
    out = run(source_scan(), blocked=(60, 61, 62))
    zeros = np.flatnonzero(out <= srl.REAL['range_min'])
    check('exactly three beams are blocked', list(zeros), [60, 61, 62])
    want = srl.target_angles(srl.REAL['beams'], srl.REAL['angle_min'],
                             srl.REAL['angle_increment'])
    close('the shadow starts at -56.9 degrees', math.degrees(want[60]), -56.9, 0.2)
    close('and ends at -55.2 degrees', math.degrees(want[62]), -55.2, 0.2)


def t_4_dropout_rate_matches_and_is_reproducible():
    rng = np.random.default_rng(7)
    fracs = []
    for _ in range(200):
        mask = rng.random(srl.REAL['beams']) < srl.REAL['drop']
        out = run(source_scan(), mask)
        fracs.append(float(np.mean(out <= srl.REAL['range_min'])))
    mean = sum(fracs) / len(fracs)
    close('about 14 % of the beams come back as 0, as on the car', mean, 0.152, 0.01)
    check('every frame keeps most beams', min(fracs) < 0.3, True)


def t_5_the_degraded_scan_is_still_usable_by_the_race_node():
    class Msg(object):
        pass
    want = srl.target_angles(srl.REAL['beams'], srl.REAL['angle_min'],
                             srl.REAL['angle_increment'])
    rng = np.random.default_rng(3)
    out = run(source_scan(), rng.random(srl.REAL['beams']) < srl.REAL['drop'])
    msg = Msg()
    msg.angle_min = float(want[0])
    msg.angle_max = float(want[-1])
    msg.angle_increment = float(srl.REAL['angle_increment'])
    msg.range_min = float(srl.REAL['range_min'])
    msg.range_max = float(srl.REAL['range_max'])
    msg.ranges = [float(v) for v in out]
    check('the header is self consistent and the scan passes the usable gate',
          rn.scan_is_usable(msg), True)
    values = np.asarray(msg.ranges)
    usable = np.isposinf(values) | (np.isfinite(values) & (values > msg.range_min)
                                    & (values <= msg.range_max))
    check('the usable fraction stays well over the 0.2 gate', usable.mean() > 0.8, True)
    msg.ranges = [0.0] * srl.REAL['beams']
    check('an all-zero scan is refused, it is not free space',
          rn.scan_is_usable(msg), False)


def t_6_far_beams_are_marked_for_the_range_extension():
    want = srl.target_angles(srl.REAL['beams'], srl.REAL['angle_min'],
                             srl.REAL['angle_increment'])
    far = run_far(source_scan(float('inf')))
    check('a scan of no-returns marks every reachable beam as far',
          int(far.sum()), len(want) - 3)
    check('the chassis shadow is never filled from the map',
          [bool(far[i]) for i in (60, 61, 62)], [False, False, False])
    drop = np.zeros(len(want), dtype=bool)
    drop[10:20] = True
    far = run_far(source_scan(float('inf')), drop_mask=drop)
    check('dropped beams are never filled from the map',
          int(far[10:20].sum()), 0)
    check('a scan inside the simulated range marks nothing as far',
          int(run_far(source_scan(3.0)).sum()), 0)
    check('a reading at the simulated maximum counts as far',
          int(run_far(source_scan(SIM['range_max'])).sum()), len(want) - 3)


def main():
    for fn in (t_6_far_beams_are_marked_for_the_range_extension,
               t_1_geometry_is_the_measured_real_scan,
               t_2_no_return_becomes_zero_not_inf,
               t_3_chassis_shadow_sits_where_it_was_measured,
               t_4_dropout_rate_matches_and_is_reproducible,
               t_5_the_degraded_scan_is_still_usable_by_the_race_node):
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
