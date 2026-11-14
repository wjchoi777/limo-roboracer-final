#!/usr/bin/env python3
"""dyn-v1: rejoin search coverage, deferred car-sized gates, stationary re-seed."""
import math
from pathlib import Path
import sys
import time
import types
import unittest

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag'), str(RACE / 'tests')]
import obstacles as ob
import racelib as rl
import race_node_real as rn
from test_safety import circle_path, make_checker

S = types.SimpleNamespace
BODY = {'length': 0.37, 'width': 0.31}


class CandidateOrder(unittest.TestCase):
    def test_every_candidate_appears_once_from_any_start(self):
        for span in (1, 4, 7, 56):
            for start in (1, 2, span, span // 2 + 1):
                order = rn.rejoin_candidate_order(start, span)
                self.assertEqual(sorted(order), list(range(1, span + 1)))
                self.assertEqual(order[0], start)

    def test_an_out_of_range_start_falls_back_to_the_first_candidate(self):
        self.assertEqual(rn.rejoin_candidate_order(0, 5)[0], 1)
        self.assertEqual(rn.rejoin_candidate_order(99, 5)[0], 1)
        self.assertEqual(rn.rejoin_candidate_order(1, 0), [])


class Stub:
    """The attributes rejoin_pick_target reads, nothing else."""

    def __init__(self, pose, path, field, checker, cfg):
        self.checker = checker
        self.field = field
        self.planner = S(mean_ds=float(path['path_ds'].mean()))
        self.path_xy = path['path_xy']
        self.path_normals = path['path_normals']
        self.path_heading = path['path_heading']
        self.n_path = len(self.path_xy)
        self.nearest_idx = int(np.argmin(((self.path_xy - np.array(pose[:2])) ** 2).sum(axis=1)))
        self.body_len, self.body_wid = BODY['length'], BODY['width']
        rj = cfg['race']['obs2']['rejoin']
        self.rejoin_search_m = float(rj['search_ahead_m'])
        self.rejoin_margin = float(rj['footprint_clear_m'])
        self.rejoin_obs_margin = float(rj['obstacle_clear_m'])
        self.rejoin_speed = float(rj['speed_mps'])
        self.rejoin_horizon = float(rj['rollout_horizon_s'])
        self.kappa_max = float(cfg['race']['control']['kappa_max'])
        self.rejoin_rejects = 0
        self.rejoin_cursor = 1
        self.rejoin_cursor_resumes = 0
        self.body_obs_clr = float('inf')
        self.v_meas = 0.0
        self.kappa_prev = 0.0
        self.plan_age_now = 0.0
        self.recovery_dynamic = ()
        self.cfg = cfg
        self.dynguard = S(horizon_s=2.0, clear_min=0.18)

    pick = rn.RaceNodeReal.rejoin_pick_target


class RejoinSearchResumes(unittest.TestCase):
    """A held car cannot change its pose, so the search must not restart."""

    def setUp(self):
        self.cfg = yaml.safe_load((RACE.parent / 'config/default_PRO.yaml').read_text())
        self.path = circle_path()
        self.checker = make_checker(self.path)
        self.field = self.checker.field
        i = 40
        p = self.path['path_xy'][i]
        nrm = self.path['path_normals'][i]
        # 0.43 m off the line, pointing 60 degrees away: the measured stall pose.
        self.pose = (float(p[0] + nrm[0] * 0.43), float(p[1] + nrm[1] * 0.43),
                     float(self.path['path_heading'][i] - 1.04))

    def stub(self):
        return Stub(self.pose, self.path, self.field, self.checker, self.cfg)

    def test_a_full_budget_finds_a_target_from_that_pose(self):
        node = self.stub()
        self.assertIsNotNone(node.pick(self.pose, 0.43, budget_s=1.0))

    def test_a_starved_budget_advances_the_cursor_and_finds_it_within_a_few_ticks(self):
        node = self.stub()
        found = None
        for tick in range(120):
            got = node.pick(self.pose, 0.43, budget_s=0.0)
            if got is not None:
                found = tick
                break
        self.assertIsNotNone(found, 'a starved search never reached a usable candidate')
        self.assertGreater(node.rejoin_cursor_resumes, 1)

    def test_without_the_cursor_a_starved_search_never_gets_past_the_first_candidates(self):
        node = self.stub()
        for _ in range(20):
            node.rejoin_cursor = 1
            if node.pick(self.pose, 0.43, budget_s=0.0) is not None:
                self.fail('the first candidate should not be usable from this pose')

    def test_a_found_target_resets_the_cursor(self):
        node = self.stub()
        node.rejoin_cursor = 7
        self.assertIsNotNone(node.pick(self.pose, 0.43, budget_s=1.0))
        self.assertEqual(node.rejoin_cursor, 1)


class DeferVehicleGate(unittest.TestCase):
    def track(self, age=0.1, size=0.37, x=2.0):
        return S(t_first=10.0 - age, size=np.array([size, size]),
                 x=np.array([x, 0.0, 0.0, 0.0]))

    def defer(self, track, hold=0.8, size=0.30, rng=1.5):
        return rn.defer_vehicle_track(track, (0.0, 0.0, 0.0), 10.0, hold, size, rng)

    def test_a_car_sized_track_seen_for_a_moment_far_ahead_is_deferred(self):
        self.assertTrue(self.defer(self.track()))

    def test_the_same_track_becomes_a_gate_once_it_has_been_watched(self):
        self.assertFalse(self.defer(self.track(age=0.9)))

    def test_a_track_close_enough_to_matter_is_never_deferred(self):
        self.assertFalse(self.defer(self.track(x=1.2)))

    def test_a_small_box_is_never_deferred(self):
        self.assertFalse(self.defer(self.track(size=0.22)))

    def test_the_hold_can_be_switched_off(self):
        self.assertFalse(self.defer(self.track(), hold=0.0))

    def test_a_broken_track_is_not_deferred(self):
        self.assertFalse(self.defer(S(t_first=float('nan'), size=np.array([0.4, 0.4]),
                                      x=np.array([2.0, 0.0, 0.0, 0.0]))))


class StationaryReseed(unittest.TestCase):
    CFG = {'enable': True, 'after_s': 2.0, 'min_interval_s': 3.0,
           'max_move_m': 0.05, 'max_events': 20}

    def due(self, untrusted=2.5, moved=0.0, since=5.0, events=0, **kw):
        cfg = dict(self.CFG)
        cfg.update(kw)
        return rn.reseed_due(untrusted, moved, since, events, cfg)

    def test_a_stationary_car_held_for_long_enough_re_seeds(self):
        self.assertTrue(self.due())

    def test_a_brief_covariance_spike_does_not_re_seed(self):
        self.assertFalse(self.due(untrusted=1.0))

    def test_a_moving_car_never_re_seeds(self):
        self.assertFalse(self.due(moved=0.4))

    def test_re_seeding_is_rate_limited(self):
        self.assertFalse(self.due(since=0.5))

    def test_re_seeding_stops_after_the_event_budget(self):
        self.assertFalse(self.due(events=20))

    def test_the_feature_can_be_switched_off(self):
        self.assertFalse(self.due(enable=False))

    def test_nonfinite_inputs_never_re_seed(self):
        self.assertFalse(self.due(untrusted=float('nan')))
        self.assertFalse(self.due(moved=float('inf')))


if __name__ == '__main__':
    unittest.main()
