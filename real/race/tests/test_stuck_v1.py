#!/usr/bin/env python3
"""stuck-v1: the recovery search picks the best target it can afford, not the
first one that passes, and it never relaxes a clearance margin to do it."""
import math
import os
import sys
import unittest
from types import SimpleNamespace as S

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import race_node_real as rn
import obstacles as ob


def straight_path(n=40, ds=0.1):
    xy = np.stack([np.arange(n) * ds, np.zeros(n)], axis=1)
    return dict(path_xy=xy, path_heading=np.zeros(n),
                path_normals=np.stack([np.zeros(n), np.ones(n)], axis=1))


def checker():
    field = S(clearance=lambda x, y: np.ones(len(x)),
              clearance_pts=lambda pts: np.ones(len(pts)))
    ch = S(dt=.05, kappa_max=2., kappa_rate=5., length=.37, width=.31, field=field)
    ch.clearances = lambda *a, **kw: ob.TrajectoryChecker.clearances(ch, *a, **kw)
    return ch


def node(path, ch, body_wall_clr=0.5):
    return S(n_path=len(path['path_xy']), rejoin_search_m=1.0, planner=S(mean_ds=.1),
             nearest_idx=0, path_xy=path['path_xy'], path_heading=path['path_heading'],
             path_normals=path['path_normals'], body_len=.37, body_wid=.31,
             field=ch.field, rejoin_margin=.03, kappa_max=2., checker=ch,
             rejoin_obs_margin=.1, body_obs_clr=1., v_meas=0., rejoin_speed=.3,
             kappa_prev=0., rejoin_horizon=3., recovery_dynamic=(), plan_age_now=0.,
             body_wall_clr=body_wall_clr)


class Scoring(unittest.TestCase):
    def t_1_keeping_the_wall_beats_being_near(self):
        near_eats_wall = rn.rejoin_candidate_score(0.3, 0.01, 0.2, 0.5, 0.03)
        far_keeps_wall = rn.rejoin_candidate_score(0.3, 0.4, 2.5, 0.5, 0.03)
        self.assertGreater(far_keeps_wall, near_eats_wall)

    def t_2_among_wall_keeping_targets_the_nearer_one_wins(self):
        near = rn.rejoin_candidate_score(0.3, 0.4, 0.5, 0.5, 0.03)
        far = rn.rejoin_candidate_score(0.3, 0.4, 2.5, 0.5, 0.03)
        self.assertGreater(near, far)

    def t_3_more_obstacle_clearance_wins_at_equal_wall_and_distance(self):
        self.assertGreater(rn.rejoin_candidate_score(0.3, 0.4, 1.0, 0.5, 0.03),
                           rn.rejoin_candidate_score(0.12, 0.4, 1.0, 0.5, 0.03))

    def t_4_a_wedged_car_can_still_pick_a_target(self):
        # Already inside the wall margin: every arc keeps "at least as much as
        # now", so the score must not collapse to the no-wall branch for all.
        self.assertGreater(rn.rejoin_candidate_score(0.3, 0.02, 1.0, 0.0, 0.03), 2.0)

    def t_5_infinite_clearance_is_capped_not_rejected(self):
        self.assertGreater(rn.rejoin_candidate_score(float('inf'), float('inf'),
                                                     1.0, 0.5, 0.03), 2.0)


class Selection(unittest.TestCase):
    def t_6_picks_the_wall_keeping_target_over_the_nearest(self):
        path = straight_path()
        ch = checker()
        n = node(path, ch)
        seen = []

        def clear(checker_, pose, target, obs_pts, **kw):
            seen.append(target)
            # the nearest acceptable target leaves 0.01 m of wall, the next one 0.4
            return (0.3, 0.01 if target[0] < 0.45 else 0.4)

        safe = lambda *a, **kw: True
        old_clear, old_future = rn.rejoin_path_clear, rn.rejoin_future_is_safe
        rn.rejoin_path_clear, rn.rejoin_future_is_safe = clear, safe
        try:
            chosen = rn.RaceNodeReal.rejoin_pick_target(n, (0., 0., 0.), 0.,
                                                        np.empty((0, 2)))
        finally:
            rn.rejoin_path_clear, rn.rejoin_future_is_safe = old_clear, old_future
        self.assertIsNotNone(chosen)
        self.assertGreater(len(seen), 1)
        self.assertGreaterEqual(path['path_xy'][chosen[0]][0], 0.45)

    def t_7_a_target_that_fails_the_guard_is_never_chosen(self):
        path = straight_path()
        ch = checker()
        n = node(path, ch)
        # every arc violates the obstacle margin: no target, and no margin is
        # relaxed to produce one (the creep fallback needs a wall-wedged car)
        old_clear = rn.rejoin_path_clear
        rn.rejoin_path_clear = lambda *a, **kw: (0.0, 1.0)
        try:
            self.assertIsNone(rn.RaceNodeReal.rejoin_pick_target(
                n, (0., 0., 0.), 0., np.empty((0, 2))))
        finally:
            rn.rejoin_path_clear = old_clear

    def t_8_search_budget_is_still_respected(self):
        path = straight_path(n=400)
        ch = checker()
        n = node(path, ch)
        n.rejoin_search_m = 20.0
        calls = []
        old_clear, old_future = rn.rejoin_path_clear, rn.rejoin_future_is_safe
        rn.rejoin_path_clear = lambda *a, **kw: calls.append(1) or (0.3, 0.4)
        rn.rejoin_future_is_safe = lambda *a, **kw: True
        try:
            rn.RaceNodeReal.rejoin_pick_target(n, (0., 0., 0.), 0.,
                                               np.empty((0, 2)), budget_s=0.0)
        finally:
            rn.rejoin_path_clear, rn.rejoin_future_is_safe = old_clear, old_future
        self.assertLessEqual(len(calls), 2)


def load_tests(loader, tests, pattern):
    suite = unittest.TestSuite()
    for case in (Scoring, Selection):
        for name in sorted(dir(case)):
            if name.startswith('t_'):
                suite.addTest(case(name))
    return suite


if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0], '-v'], exit=True)
