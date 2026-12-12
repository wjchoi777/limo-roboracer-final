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
            for start in sorted({1, min(2, span), span, span // 2 + 1}):
                order = rn.rejoin_candidate_order(start, span)
                self.assertEqual(sorted(order), list(range(1, span + 1)))
                self.assertEqual(order[0], start)

    def test_an_out_of_range_start_falls_back_to_the_first_candidate(self):
        self.assertEqual(rn.rejoin_candidate_order(0, 5)[0], 1)
        self.assertEqual(rn.rejoin_candidate_order(99, 5)[0], 1)
        self.assertEqual(rn.rejoin_candidate_order(1, 0), [])


class Stub:
    """The attributes rejoin_pick_target reads, nothing else."""

    def log(self, text):
        self.logs.append(text)

    def __init__(self, pose, path, field, checker, cfg):
        self.logs = []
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
        self.rejoin_dt = float(rj.get('rollout_dt_s', 0.05))
        self.rejoin_budget_s = float(rj.get('search_budget_ms', 20.0)) / 1000.0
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
        self.cfg = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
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

    def test_an_exhausted_budget_still_tries_one_candidate_and_remembers_the_next(self):
        node = self.stub()
        node.pick(self.pose, 0.43, budget_s=-1.0)
        self.assertEqual(node.rejoin_cursor, 2)
        self.assertEqual(node.rejoin_cursor_resumes, 1)

    def test_repeated_exhausted_ticks_walk_the_whole_span_instead_of_retrying_one(self):
        node = self.stub()
        span = max(4, int(round(node.rejoin_search_m / node.planner.mean_ds))) - 1
        seen = []
        for _ in range(span):
            seen.append(node.rejoin_cursor)
            node.pick(self.pose, 0.43, budget_s=-1.0)
        self.assertEqual(sorted(seen), list(range(1, span + 1)))
        self.assertEqual(node.rejoin_cursor, 1)

    def test_a_raising_clearance_check_is_reported_instead_of_silently_holding(self):
        def boom(*a, **k):
            raise RuntimeError('clearance backend is gone')
        node = self.stub()
        node.checker = S(dt=self.checker.dt, kappa_max=self.checker.kappa_max,
                         kappa_rate=self.checker.kappa_rate, length=BODY['length'],
                         width=BODY['width'], clearances=boom)
        self.assertIsNone(node.pick(self.pose, 0.43, budget_s=1.0))
        self.assertTrue(any('rejoin clearance check raised' in m for m in node.logs))

    def test_a_found_target_resets_the_cursor(self):
        node = self.stub()
        node.rejoin_cursor = 7
        self.assertIsNotNone(node.pick(self.pose, 0.43, budget_s=1.0))
        self.assertEqual(node.rejoin_cursor, 1)


class RejoinHandsBackWhenItFindsNothing(unittest.TestCase):
    """Standing still fails Fully Autonomous after 5 s, so a recovery that finds
    no target while the nominal plan is open must give control back."""

    def node(self, **kw):
        n = S(rejoin_armed=True, rejoin_state='forward', rejoin_since=0.0,
              rejoin_trigger=0.35, rejoin_clear=0.15, rejoin_clear_heading=0.25,
              rejoin_blocked_since=None, rejoin_block_s=0.5, rejoin_handover_s=3.0,
              rejoin_suppress_s=2.0, rejoin_suppressed_until=0.0, rejoin_giveups=0,
              rejoin_handovers=0,
              rejoin_events=[], depart_events=[], max_lat_err_seen=0.0,
              moved_window_m=0.0, motion_eps=0.02, lat_i=0.0, rejoin_target=None,
              rejoin_obs_pts=None, rejoin_snap_off=None, args=S(mode='unified'),
              nearest_idx=0, rejoin_speed=0.3, last_cmd=(0.3, 0.0),
              rejoin_trigger_hold_s=0.0,
              logs=[])
        n.log = n.logs.append
        n.run_time = lambda: 10.0
        n.rejoin_pick_target = lambda *a, **k: None
        for k2, v in kw.items():
            setattr(n, k2, v)
        return n

    def tick(self, n, now, lat=0.5, nominal_blocked=False):
        return rn.RaceNodeReal.rejoin_tick(n, now, (0., 0., 0.), lat,
                                           nominal_blocked, 0.0)

    def test_it_holds_while_the_give_up_time_has_not_passed(self):
        n = self.node()
        self.assertEqual(self.tick(n, 100.0), {'reachable': False})
        self.assertEqual(self.tick(n, 102.0), {'reachable': False})
        self.assertEqual(n.rejoin_state, 'forward')
        self.assertEqual(n.rejoin_giveups, 0)

    def test_it_hands_back_to_path_following_after_the_give_up_time(self):
        n = self.node()
        self.tick(n, 100.0)
        self.assertIsNone(self.tick(n, 104.0))
        self.assertEqual(n.rejoin_state, 'off')
        self.assertEqual(n.rejoin_giveups, 1)
        self.assertEqual(n.rejoin_suppressed_until, 106.0)
        self.assertTrue(any('handing back' in m for m in n.logs))

    def test_a_blocked_plan_hands_over_too(self):
        # The old behaviour kept the recovery on exactly when the plan was also
        # blocked, and the pair deadlocked at zero speed (12/12, 587 rows).
        n = self.node()
        self.tick(n, 100.0, nominal_blocked=True)
        self.assertIsNone(self.tick(n, 104.0, nominal_blocked=True))
        self.assertEqual(n.rejoin_giveups, 1)

    def test_the_cooldown_stops_an_immediate_retrigger(self):
        n = self.node(rejoin_state='off', rejoin_suppressed_until=110.0)
        self.assertIsNone(self.tick(n, 105.0, lat=0.9))
        self.assertEqual(n.rejoin_state, 'off')
        self.assertEqual(self.tick(n, 111.0, lat=0.9), {'reachable': False})
        self.assertEqual(n.rejoin_state, 'forward')

    def test_an_open_plan_gets_the_hand_back(self):
        n = self.node()
        self.tick(n, 100.0)
        self.assertIsNone(self.tick(n, 104.0))
        self.assertEqual(n.rejoin_giveups, 1)

    def test_a_blocked_plan_never_reverses_while_handing_over(self):
        n = self.node()
        self.tick(n, 100.0, nominal_blocked=True)
        self.tick(n, 104.0, nominal_blocked=True)
        self.assertEqual(n.rejoin_handovers, 0)
        self.assertEqual(n.rejoin_giveups, 1)
        self.assertEqual(n.rejoin_state, 'off')
        self.assertTrue(any('handing back' in m for m in n.logs))


class DeferVehicleGate(unittest.TestCase):
    def track(self, age=0.1, size=0.37, x=2.0, moved=0.0):
        return S(t_first=10.0 - age, size=np.array([size, size]),
                 x=np.array([x, 0.0, 0.0, 0.0]), displacement=moved)

    def defer(self, track, hold=0.8, size=0.30, rng=1.5, disp=0.0):
        return rn.defer_vehicle_track(track, (0.0, 0.0, 0.0), 10.0, hold, size, rng, disp)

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

    def test_a_cluster_that_has_already_drifted_is_deferred_whatever_its_size(self):
        small_mover = self.track(size=0.20, moved=0.18)
        self.assertFalse(self.defer(small_mover))
        self.assertTrue(self.defer(small_mover, disp=0.12))

    def test_a_standing_box_is_still_a_gate_with_the_drift_rule_on(self):
        self.assertFalse(self.defer(self.track(size=0.20, moved=0.03), disp=0.12))

    def test_the_drift_rule_still_respects_the_watch_time_and_the_range(self):
        self.assertFalse(self.defer(self.track(size=0.20, moved=0.5, age=0.9), disp=0.12))
        self.assertFalse(self.defer(self.track(size=0.20, moved=0.5, x=1.2), disp=0.12))

    def test_a_track_without_a_displacement_field_is_handled(self):
        self.assertTrue(self.defer(S(t_first=9.9, size=np.array([0.37, 0.37]),
                                     x=np.array([2.0, 0.0, 0.0, 0.0])), disp=0.12))

    def test_a_broken_track_is_not_deferred(self):
        self.assertFalse(self.defer(S(t_first=float('nan'), size=np.array([0.4, 0.4]),
                                      x=np.array([2.0, 0.0, 0.0, 0.0]))))


class VisualisationThrottle(unittest.TestCase):
    """RViz topics must not cost a scan callback anything when nobody listens."""

    class Pub:
        def __init__(self, subs):
            self.subs = subs
            self.sent = 0

        def get_subscription_count(self):
            return self.subs

        def publish(self, msg):
            self.sent += 1

    def node(self, subs=1, period=0.5):
        n = S(viz_period=period, _viz_last=0.0, viz_skipped=0,
              local_pub=self.Pub(subs), obs_pub=self.Pub(subs),
              path_xy=np.zeros((4, 2)), path_normals=np.zeros((4, 2)),
              path_heading=np.zeros(4), n_path=4)
        from builtin_interfaces.msg import Time
        n.get_clock = lambda: S(now=lambda: S(to_msg=lambda: Time()))
        return n

    def call(self, n, obs=((1.0, 2.0),)):
        rn.RaceNodeReal.publish_local(n, [0, 1], [0.0, 0.0], list(obs))

    def test_nothing_is_built_when_nobody_subscribes(self):
        n = self.node(subs=0)
        self.call(n)
        self.assertEqual(n.local_pub.sent, 0)
        self.assertEqual(n.obs_pub.sent, 0)
        self.assertEqual(n.viz_skipped, 1)

    def test_a_subscriber_gets_it_but_only_at_the_configured_rate(self):
        n = self.node(subs=1, period=60.0)
        self.call(n)
        self.assertEqual(n.local_pub.sent, 1)
        self.call(n)
        self.assertEqual(n.local_pub.sent, 1)

    def test_a_zero_rate_switches_it_off(self):
        n = self.node(subs=1, period=0.0)
        self.call(n)
        self.assertEqual(n.local_pub.sent, 0)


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
