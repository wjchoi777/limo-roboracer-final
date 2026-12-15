#!/usr/bin/env python3
"""Behind a slow or parked car, stop far enough back that steering round it stays possible."""
import math
from pathlib import Path
import sys
import types
import unittest

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag'), str(RACE / 'tests')]
import obstacles as ob
import race_node_real as rn
from test_safety import circle_path, make_checker
import test_blocked_creep as tbc

BODY = {'length': 0.37, 'width': 0.31}
CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())


def track(path, idx, lat=0.0, speed=0.0, static=False, motion_hint=False, tid=7):
    p = path['path_xy'][idx] + path['path_normals'][idx] * lat
    h = float(path['path_heading'][idx])
    v = np.array([speed * math.cos(h), speed * math.sin(h)])
    return types.SimpleNamespace(
        id=tid, kind='rival-sized', confirmed=True, static=static, motion_hint=motion_hint,
        origin=p.copy(), pos=lambda p=p: p.copy(), vel=lambda v=v: v.copy(),
        radius=lambda: 0.25)


class GapFloor(unittest.TestCase):
    def setUp(self):
        self.path = circle_path()
        self.checker = make_checker(self.path)
        self.ds = float(self.path['path_ds'][0])

    def guard(self, gap=None):
        cfg = dict(CFG['race']['obs2']['dynamic'])
        if gap is not None:
            cfg['follow_gap_min_m'] = gap
        return ob.DynamicGuard(self.path, cfg, BODY)

    def factory(self, offset=None, idx=100):
        x = self.path['path_xy'][idx]
        pose = (float(x[0]), float(x[1]), float(self.path['path_heading'][idx]))
        full = np.zeros(len(self.path['path_xy'])) if offset is None else offset

        def make(speed):
            return [self.checker.rollout_fast(pose, max(speed, 0.0), 0.0, full,
                                              horizon=2.0, start_idx=idx)]
        return make

    def ahead_idx(self, nose_gap):
        centre = nose_gap + 0.25 + 0.5 * BODY['length']
        return 100 + int(round(centre / self.ds))

    def test_a_parked_car_closer_than_the_floor_holds_us_still(self):
        tr = track(self.path, self.ahead_idx(1.0))
        res = self.guard().assess_motion(self.factory(), 0.8, [tr])
        self.assertEqual(res['speed_cap'], 0.0)
        self.assertEqual(res['action'], 'stop')
        self.assertTrue(res.get('gap_floor'))

    def test_the_old_guard_would_have_crept_in_at_the_same_spot(self):
        tr = track(self.path, self.ahead_idx(1.0))
        res = self.guard(gap=0.0).assess_motion(self.factory(), 0.8, [tr])
        self.assertGreater(res['speed_cap'] if res['speed_cap'] is not None else 0.8, 0.0)

    def test_far_behind_a_parked_car_we_still_close_in_but_slow(self):
        tr = track(self.path, self.ahead_idx(2.5))
        res = self.guard().assess_motion(self.factory(), 0.8, [tr])
        cap = 0.8 if res['speed_cap'] is None else res['speed_cap']
        self.assertGreater(cap, 0.0)
        self.assertLessEqual(cap, 0.8)

    def test_a_slow_car_inside_the_floor_is_followed_at_its_speed(self):
        tr = track(self.path, self.ahead_idx(1.0), speed=0.5)
        res = self.guard().assess_motion(self.factory(), 0.8, [tr])
        self.assertAlmostEqual(res['speed_cap'], 0.5, delta=0.05)

    def test_a_plan_that_steers_round_the_car_is_not_held(self):
        i = self.ahead_idx(1.0)
        off = np.zeros(len(self.path['path_xy']))
        off[100:i + 40] = 0.75
        off[100:110] = np.linspace(0.0, 0.75, 10)
        tr = track(self.path, i, lat=-0.1)
        res = self.guard().assess_motion(self.factory(off), 0.8, [tr])
        self.assertFalse(res.get('gap_floor', False))

    def test_a_static_car_is_left_to_the_planner(self):
        tr = track(self.path, self.ahead_idx(1.0), static=True)
        res = self.guard().assess_motion(self.factory(), 0.8, [tr])
        self.assertFalse(res.get('gap_floor', False))
        self.assertEqual(res['action'], 'none')

    def test_pro_config_turns_it_on_and_limo1_does_not(self):
        self.assertEqual(CFG['race']['obs2']['dynamic']['follow_gap_min_m'], 1.3)
        limo1 = yaml.safe_load((RACE.parent / 'config/default_LIMO1.yaml').read_text())
        self.assertNotIn('follow_gap_min_m', limo1['race']['obs2']['dynamic'])


class CreepRetries(unittest.TestCase):
    def test_a_given_up_creep_tries_again_after_the_retry_time(self):
        n = tbc.node(bcreep_retry_s=5.0, bcreep_gave_up_t=None)
        tbc.tick(n, 100.0)
        tbc.tick(n, 101.1)
        v, reasons = tbc.tick(n, 111.2)
        self.assertIn('creep_given_up', reasons)
        self.assertIn('creep_given_up', tbc.tick(n, 115.0)[1])
        v, reasons = tbc.tick(n, 116.3)
        self.assertAlmostEqual(v, 0.1)
        self.assertEqual(reasons, [])
        self.assertTrue(any('다시 시도' in m for m in n.logs))

    def test_without_the_setting_it_stays_given_up(self):
        n = tbc.node()
        tbc.tick(n, 100.0)
        tbc.tick(n, 101.1)
        tbc.tick(n, 111.2)
        self.assertIn('creep_given_up', tbc.tick(n, 200.0)[1])

    def test_pro_config_retries_every_five_seconds(self):
        self.assertEqual(CFG['race']['obs2']['blocked_creep']['retry_after_s'], 5.0)


if __name__ == '__main__':
    unittest.main()
