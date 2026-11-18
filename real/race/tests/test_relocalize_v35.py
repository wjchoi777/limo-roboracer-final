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
import racelib as rl
import relocalize as rz

FAILS = []
MAP = os.path.join(RACE, 'maps', 'sim_track', 'map.yaml')
PATH = os.path.join(RACE, 'maps', 'sim_track', 'global_path.npz')
LIDAR = (0.124, 0.0, 0.0)
_CACHE = {}


def check(name, got, want):
    ok = got == want
    print('%-72s got %-26s want %-26s %s' % (name, got, want, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def le(name, got, limit):
    ok = got <= limit
    print('%-72s got %-26.4f <= %-13.4f %s' % (name, got, limit, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def world():
    if 'w' not in _CACHE:
        free, occ, res, origin, _ = rl.load_map(MAP)
        field = rl.WallField(rl.drivable_mask(free, occ, res, origin, None,
                                              hole_fill_max_m2=1.2), res, origin, max_dist=4.0)
        d = np.load(PATH)
        cfg = rz.config({})
        _CACHE['w'] = (field, d['path_xy'], d['path_heading'], cfg,
                       rz.inside_field(field, cfg['cap_m']))
    return _CACHE['w']


def truth(path_xy, path_heading, i, lat=0.0, dyaw=0.0):
    h = float(path_heading[i])
    nx, ny = -math.sin(h), math.cos(h)
    return (float(path_xy[i, 0]) + nx * lat, float(path_xy[i, 1]) + ny * lat,
            rl.wrap(h + dyaw))


def scan_at(field, pose, rng=None, sigma=0.0, drop=0.0):
    r, a = rz.synth_scan(field, pose, LIDAR, 360, 8.0)
    if rng is not None:
        if sigma:
            r = r + rng.normal(0, sigma, len(r))
        if drop:
            r[rng.random(len(r)) < drop] = float('inf')
    return r, a


def t_1_the_cost_is_small_where_the_car_is_and_large_elsewhere():
    field, pxy, phd, cfg, inside = world()
    rng = np.random.default_rng(1)
    worst_true = 0.0
    best_wrong = 9.0
    for i in (0, 200, 400, 600):
        p = truth(pxy, phd, i)
        r, a = scan_at(field, p, rng, 0.05, 0.15)
        rr, aa = rz.thin_scan(r, a, cfg)
        worst_true = max(worst_true, rz.pose_cost(field, inside, p, rr, aa, LIDAR,
                                                  cfg['cap_m'], cfg['trim']))
        for j in range(0, len(pxy), 50):
            if min(abs(j - i), len(pxy) - abs(j - i)) < 80:
                continue
            best_wrong = min(best_wrong, rz.pose_cost(field, inside, truth(pxy, phd, j),
                                                      rr, aa, LIDAR, cfg['cap_m'], cfg['trim']))
    le('cost at the true pose stays under the gate', worst_true, 0.14)
    check('cost anywhere else is over the gate', best_wrong > 0.14, True)


def t_2_the_gate_limit_sits_between_the_two():
    field, pxy, phd, cfg, inside = world()
    rng = np.random.default_rng(2)
    p = truth(pxy, phd, 300)
    r, a = scan_at(field, p, rng, 0.05, 0.15)
    rr, aa = rz.thin_scan(r, a, cfg)
    costs = {}
    for off in (0.0, 0.1, 0.2, 0.3, 0.5):
        costs[off] = rz.pose_cost(field, inside, truth(pxy, phd, 300, lat=off), rr, aa,
                                  LIDAR, cfg['cap_m'], cfg['trim'])
        print('   lateral %.2f m -> cost %.4f' % (off, costs[off]))
    le('a correct pose passes with room to spare', costs[0.0], 0.10)
    le('0.1 m off still passes', costs[0.1], 0.14)
    check('0.2 m off is already rejected', costs[0.2] > 0.14, True)
    check('0.3 m off is rejected', costs[0.3] > 0.14, True)
    check('0.5 m off is rejected', costs[0.5] > 0.14, True)
    check('the cost grows with the error', sorted(costs.values()) == list(costs.values()), True)


def t_3_the_trimmed_cost_survives_unmapped_objects():
    field, pxy, phd, cfg, inside = world()
    rng = np.random.default_rng(3)
    p = truth(pxy, phd, 500)
    r, a = scan_at(field, p, rng, 0.05, 0.1)
    k = rng.random(len(r)) < 0.25
    r[k] = rng.uniform(0.3, 3.0, int(k.sum()))
    rr, aa = rz.thin_scan(r, a, cfg)
    c = rz.pose_cost(field, inside, p, rr, aa, LIDAR, cfg['cap_m'], cfg['trim'])
    le('a quarter of the scan on unmapped objects still passes', c, 0.14)
    plain = rz.match_cost(field, inside, rz.points_at(p, rr, aa, LIDAR), cfg['cap_m'], 1.0)
    check('the untrimmed mean would have been worse', plain > c, True)


def t_4_what_the_search_accepts_is_right():
    field, pxy, phd, cfg, inside = world()
    rng = np.random.default_rng(4)
    accepted = 0
    worst = 0.0
    worst_cross = 0.0
    worst_yaw = 0.0
    total = 0
    for i in range(0, len(pxy), 40):
        for lat, dyaw in ((0.0, 0.0), (0.2, -0.1)):
            total += 1
            p = truth(pxy, phd, i, lat, dyaw)
            r, a = scan_at(field, p, rng, 0.05, 0.15)
            out = rz.search(field, pxy, phd, r, a, LIDAR, cfg, inside)
            if not out['ok']:
                continue
            accepted += 1
            dx, dy = out['pose'][0] - p[0], out['pose'][1] - p[1]
            worst = max(worst, math.hypot(dx, dy))
            worst_cross = max(worst_cross,
                              abs(-dx * math.sin(p[2]) + dy * math.cos(p[2])))
            worst_yaw = max(worst_yaw, abs(rl.wrap(out['pose'][2] - p[2])))
    print('   accepted %d of %d placements' % (accepted, total))
    check('the search accepted something', accepted > 0, True)
    le('every accepted answer is within 0.35 m of the truth', worst, 0.35)
    le('across the track, within 0.15 m', worst_cross, 0.15)
    le('heading, within 0.05 rad', worst_yaw, 0.05)


def t_5_an_ambiguous_place_is_refused_not_guessed():
    field, pxy, phd, cfg, inside = world()
    rng = np.random.default_rng(5)
    refused = 0
    for i in range(0, len(pxy), 40):
        p = truth(pxy, phd, i)
        r, a = scan_at(field, p, rng, 0.05, 0.15)
        out = rz.search(field, pxy, phd, r, a, LIDAR, cfg, inside)
        if not out['ok']:
            refused += 1
            check('a refusal says why (idx %d)' % i, bool(out['why']), True)
            break
    check('the track has places the search refuses', refused > 0, True)


def t_6_a_scan_with_nothing_in_it_is_refused():
    field, pxy, phd, cfg, inside = world()
    r = np.full(360, float('inf'))
    a = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    out = rz.search(field, pxy, phd, r, a, LIDAR, cfg, inside)
    check('an empty scan is refused', out['ok'], False)
    check('and it says so', 'beams' in out['why'], True)
    check('no pose is invented', out['pose'], None)


def t_7_the_shipped_config_is_the_one_that_was_measured():
    import yaml
    with open(os.path.join(REAL, 'config', 'robot.yaml')) as fh:
        cfg = yaml.safe_load(fh)
    s = cfg['race']['localization']['search']
    check('search is on', s['enable'], True)
    check('cost limit', s['cost_max_m'], 0.14)
    check('margin limit', s['margin_min_m'], 0.05)
    check('runner-up separation', s['separate_m'], 4.0)
    check('gate limit matches the search cost limit',
          cfg['race']['selfcheck']['match_max_m'], 0.14)
    check('a wrong pose is waited on, not failed instantly',
          cfg['race']['selfcheck']['match_wait_s'], 180.0)


def main():
    for fn in (t_1_the_cost_is_small_where_the_car_is_and_large_elsewhere,
               t_2_the_gate_limit_sits_between_the_two,
               t_3_the_trimmed_cost_survives_unmapped_objects,
               t_4_what_the_search_accepts_is_right,
               t_5_an_ambiguous_place_is_refused_not_guessed,
               t_6_a_scan_with_nothing_in_it_is_refused,
               t_7_the_shipped_config_is_the_one_that_was_measured):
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
