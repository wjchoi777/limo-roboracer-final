#!/usr/bin/env python3
"""The creep stage must stay available while it is the only plan that works.

A creep solution used to clear blocked_since, so the next tick ran without
stage 3, held at cap 0, waited restart_after_s again and only then crept for
one tick: a ~10 % duty cycle at 0.1 m/s, which is the stop-and-go the real
car logged.
"""
import math
from pathlib import Path
import sys
import time
import unittest

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag')]
import frenet_planner as fp
import obstacles as ob
import racelib as rl

CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
CFG1 = yaml.safe_load((RACE.parent / 'config/default_LIMO1.yaml').read_text())
BODY = {'length': 0.322, 'width': 0.31}


def corridor(narrow_at=2.0, wide=0.70, narrow=0.35, n=200, length=10.0):
    res, origin = 0.05, (-1.0, -1.5)
    h, w = int(3.0 / res), int(12.0 / res)
    ys = origin[1] + (h - 1 - np.arange(h) + 0.5) * res
    xs = origin[0] + (np.arange(w) + 0.5) * res
    lim = np.where(xs < narrow_at, wide, narrow)
    free = (ys[:, None] <= lim[None, :]) & (ys[:, None] >= -wide)
    free &= (xs[None, :] >= -0.5) & (xs[None, :] <= length + 0.5)
    field = rl.WallField(free, res, origin, max_dist=2.0)
    px = np.linspace(0.0, length, n)
    path = {'path_xy': np.stack([px, np.zeros(n)], axis=1),
            'path_normals': np.stack([np.zeros(n), np.ones(n)], axis=1),
            'path_heading': np.zeros(n), 'path_ds': np.full(n, length / n),
            'path_kappa': np.zeros(n), 'left_b': np.full(n, wide),
            'right_b': np.full(n, wide), 'path_speed': np.full(n, 1.0)}
    return field, path


def planner():
    field, path = corridor()
    fc = dict(CFG['race']['obs2']['frenet'])
    fc.update(kappa_max=2.0, a_lat_max=1.4, a_long_max=0.6)
    ctl = dict(CFG['race']['control'])
    ctl['lookahead_min'] = ctl['lookahead_min_m']
    ctl['avoid_control'] = CFG['race']['obs2']['avoid_control']
    pl = fp.FrenetPlanner(field, path, fc, BODY,
                          plan_cfg=dict(CFG['race']['obs2']['plan']))
    pl.attach_checker(ob.TrajectoryChecker(path, field, ctl, BODY,
                                           CFG['race']['obs2']['rollout']))
    return pl, path


BOX = np.array([[3.0 + dx, -0.25 + dy] for dx in (-0.1, 0.0, 0.1)
                for dy in (-0.1, 0.0, 0.1)])


def run(pl, path, d0, prev=None):
    n = len(path['path_xy'])
    prev = np.zeros(n) if prev is None else prev
    idxs, off, cap, info = pl.plan(36, 40, 5, BOX, prev, 1.0,
                                   pose=(float(path['path_xy'][36, 0]), d0, 0.0),
                                   v=0.5, kappa0=0.0, static_obs=BOX)
    full = np.zeros(n)
    full[idxs] = off
    return float(cap.min()), float(cap.max()), info, full


class OffPathWithAGate(unittest.TestCase):
    def test_a_centred_car_plans_the_pass(self):
        pl, path = planner()
        lo, hi, info, _ = run(pl, path, 0.0)
        self.assertGreater(hi, 0.0)
        self.assertTrue(all(i.get('feasible') for i in info))

    def test_an_offset_car_holds_once_then_creeps(self):
        pl, path = planner()
        lo, hi, info, _ = run(pl, path, 0.45)
        self.assertEqual(hi, 0.0)
        self.assertIsNotNone(pl.blocked_since)
        pl.blocked_since = time.monotonic() - (pl.restart_after + 0.1)
        lo, hi, info, off = run(pl, path, 0.45)
        self.assertGreater(hi, 0.0)
        self.assertEqual(max(int(i.get('relax_stage', 0)) for i in info), 3)
        self.assertLess(abs(off[60]), 0.45)

    def test_the_creep_stays_available_on_the_next_tick(self):
        pl, path = planner()
        run(pl, path, 0.45)
        pl.blocked_since = time.monotonic() - (pl.restart_after + 0.1)
        run(pl, path, 0.45)
        self.assertIsNotNone(pl.blocked_since, 'a creep plan must not clear the timer')
        lo, hi, info, _ = run(pl, path, 0.45)
        self.assertGreater(hi, 0.0, 'the second tick fell back to a hold: stop-and-go')

    def test_a_normal_plan_clears_the_timer(self):
        pl, path = planner()
        run(pl, path, 0.45)
        pl.blocked_since = time.monotonic() - (pl.restart_after + 0.1)
        run(pl, path, 0.45)
        lo, hi, info, _ = run(pl, path, 0.0)
        self.assertGreater(hi, 0.0)
        self.assertIsNone(pl.blocked_since)
        self.assertLess(max(int(i.get('relax_stage', 0)) for i in info), 3)


class RestartTime(unittest.TestCase):
    def test_both_configs_reach_the_creep_stage_in_one_second(self):
        for name, cfg in (('PRO', CFG), ('LIMO1', CFG1)):
            self.assertEqual(cfg['race']['obs2']['frenet']['restart_after_s'], 1.0, name)

    def test_the_creep_margins_are_untouched(self):
        for name, cfg in (('PRO', CFG), ('LIMO1', CFG1)):
            fr = cfg['race']['obs2']['frenet']
            self.assertEqual(fr['creep_mps'], 0.1, name)
            self.assertEqual(fr['creep_obs_clear_m'], 0.01, name)
            self.assertEqual(fr['creep_wall_clear_m'], 0.0, name)


if __name__ == '__main__':
    unittest.main()
