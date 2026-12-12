#!/usr/bin/env python3
"""A clear path must never be refused because the recovery found no target.

12/12 real car: 587 rows of blocked;rejoin_blocked with state=rejoin and
n_static=0. The frenet plan held cap 0 because it could not return to the
path from the measured offset, the rejoin search found no reachable target,
and the give-up path was disabled exactly then (not nominal_blocked), so
nothing could escape.
"""
from pathlib import Path
import sys
import types
import unittest

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag')]
import race_node_real as rn

import yaml
CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
CFG1 = yaml.safe_load((RACE.parent / 'config/default_LIMO1.yaml').read_text())


def state(**kw):
    st = {'v_arc': 1.0, 'speed_max': 1.0, 'plan_cap': 1.0, 'dyn_cap': None,
          'dyn_action': 'none', 'tf_age': 0.0, 'tf_slow': 0.2, 'tf_stop': 0.5,
          'tf_slow_factor': 0.4, 'plan_age': 0.1, 'plan_stop_after': 1.5,
          'plan_slow_after': 0.6, 'plan_slow_factor': 0.4, 'scan_age': 0.1,
          'scan_stop_after': 1.0, 'rejoining': False, 'rejoin_speed': 0.3,
          'rejoin_reachable': True, 'v_min': 0.1, 'v_gain': 1.0,
          'estop': False, 'halted': False}
    st.update(kw)
    return st


class RejoinIsNotAStopReason(unittest.TestCase):
    def test_no_target_with_an_open_plan_still_drives(self):
        v, reasons = rn.decide_speed(state(rejoining=True, rejoin_reachable=False,
                                           plan_cap=0.8))
        self.assertNotIn('rejoin_blocked', reasons)
        self.assertEqual(reasons, [])
        self.assertGreater(v, 0.0)

    def test_the_recovery_speed_cap_still_applies(self):
        v, _ = rn.decide_speed(state(rejoining=True, rejoin_reachable=False, plan_cap=0.8))
        self.assertLessEqual(v, 0.3 + 1e-9)

    def test_a_blocked_plan_is_still_a_stop_reason_on_its_own(self):
        v, reasons = rn.decide_speed(state(rejoining=True, rejoin_reachable=False,
                                           plan_cap=0.0))
        self.assertIn('blocked', reasons)
        self.assertEqual(v, 0.0)

    def test_the_guard_and_the_estop_still_stop_the_car(self):
        for kw, reason in ((dict(estop=True), 'estop'), (dict(halted=True), 'halted'),
                           (dict(dyn_action='stop'), 'dynamic_stop'),
                           (dict(scan_age=2.0), 'scan_stale'),
                           (dict(tf_age=1.0), 'sensor_stale'),
                           (dict(plan_age=None), 'no_plan')):
            v, reasons = rn.decide_speed(state(**kw))
            self.assertIn(reason, reasons)
            self.assertEqual(v, 0.0)


class HandoverAlwaysHappens(unittest.TestCase):
    def node(self, **kw):
        n = types.SimpleNamespace(
            rejoin_armed=True, rejoin_state='forward', rejoin_since=0.0,
            rejoin_trigger=0.35, rejoin_clear=0.15, rejoin_clear_heading=0.25,
            rejoin_blocked_since=None, rejoin_block_s=0.5, rejoin_handover_s=0.5,
            rejoin_suppress_s=2.0, rejoin_suppressed_until=0.0, rejoin_giveups=0,
            rejoin_handovers=0, rejoin_events=[], depart_events=[],
            max_lat_err_seen=0.0, moved_window_m=0.0, motion_eps=0.02, lat_i=0.0,
            rejoin_target=None, rejoin_obs_pts=None, rejoin_snap_off=None,
            nearest_idx=0, rejoin_speed=0.3, last_cmd=None, logs=[])
        n.log = n.logs.append
        n.run_time = lambda: 10.0
        n.rejoin_pick_target = lambda *a, **k: None
        for k, v in kw.items():
            setattr(n, k, v)
        return n

    def tick(self, n, now, lat=0.5, nominal_blocked=False):
        return rn.RaceNodeReal.rejoin_tick(n, now, (0., 0., 0.), lat, nominal_blocked, 0.0)

    def test_a_blocked_plan_no_longer_locks_the_recovery_on(self):
        n = self.node()
        self.tick(n, 100.0, nominal_blocked=True)
        self.assertIsNone(self.tick(n, 100.6, nominal_blocked=True))
        self.assertEqual(n.rejoin_state, 'off')
        self.assertEqual(n.rejoin_giveups, 1)

    def test_it_hands_over_within_half_a_second(self):
        n = self.node()
        self.tick(n, 100.0)
        self.assertEqual(self.tick(n, 100.3), {'reachable': False})
        self.assertIsNone(self.tick(n, 100.6))
        self.assertEqual(n.rejoin_state, 'off')

    def test_a_held_car_that_was_commanded_zero_is_not_called_blocked(self):
        n = self.node(rejoin_pick_target=lambda *a, **k: (7, 1.0, 0.2),
                      moved_window_m=0.0, last_cmd=(0.0, 0.0))
        out = self.tick(n, 100.0)
        self.assertEqual(out['reachable'], True)
        self.assertIsNone(n.rejoin_blocked_since)

    def test_a_car_that_was_told_to_move_and_did_not_is_still_blocked(self):
        n = self.node(rejoin_pick_target=lambda *a, **k: (7, 1.0, 0.2),
                      moved_window_m=0.0, last_cmd=(0.3, 0.0))
        self.tick(n, 100.0)
        self.assertEqual(n.rejoin_blocked_since, 100.0)


class AFullSpeedPullInIsNotARecovery(unittest.TestCase):
    """Q1 starts 0.37 m off the path point; path following closes that at
    1.0 m/s in 1.4 s, while the recovery would crawl at 0.3 m/s for 8 s."""
    def node(self, **kw):
        kw.setdefault('last_cmd', (1.0, 0.0))
        return HandoverAlwaysHappens().node(rejoin_state='off', rejoin_trigger_hold_s=1.0,
                                            _rejoin_hi_since=None, **kw)

    def tick(self, n, now, lat, nominal_blocked=False):
        return rn.RaceNodeReal.rejoin_tick(n, now, (0., 0., 0.), lat, nominal_blocked, 0.0)

    def test_a_transient_excursion_is_left_to_the_controller(self):
        n = self.node()
        self.assertIsNone(self.tick(n, 100.0, 0.374))
        self.assertIsNone(self.tick(n, 100.5, 0.2))
        self.assertIsNone(self.tick(n, 101.4, 0.0))
        self.assertEqual(n.rejoin_state, 'off')
        self.assertEqual(n.rejoin_events, [])

    def test_a_persistent_error_still_gets_the_recovery(self):
        n = self.node(rejoin_pick_target=lambda *a, **k: (3, 1.0, 0.1))
        self.assertIsNone(self.tick(n, 100.0, 0.40))
        self.assertIsNone(self.tick(n, 100.9, 0.42))
        out = self.tick(n, 101.1, 0.41)
        self.assertEqual(n.rejoin_state, 'forward')
        self.assertTrue(out['reachable'])

    def test_a_blocked_plan_never_waits(self):
        n = self.node(rejoin_pick_target=lambda *a, **k: (3, 1.0, 0.1))
        out = self.tick(n, 100.0, 0.05, nominal_blocked=True)
        self.assertEqual(n.rejoin_state, 'forward')
        self.assertTrue(out['reachable'])

    def test_time_spent_held_by_something_else_does_not_count(self):
        # Q1: the covariance gate stops the car mid-excursion, so the error
        # cannot shrink; the recovery must not read that as a failure.
        n = self.node(rejoin_pick_target=lambda *a, **k: (3, 1.0, 0.1),
                      last_cmd=(0.0, 0.0))
        self.assertIsNone(self.tick(n, 100.0, 0.52))
        self.assertIsNone(self.tick(n, 101.5, 0.52))
        self.assertEqual(n.rejoin_state, 'off')
        n.last_cmd = (1.0, 0.0)
        self.assertIsNone(self.tick(n, 101.6, 0.52))
        out = self.tick(n, 102.7, 0.52)
        self.assertEqual(n.rejoin_state, 'forward')
        self.assertTrue(out['reachable'])

    def test_dropping_under_the_trigger_clears_the_timer(self):
        n = self.node()
        self.tick(n, 100.0, 0.40)
        self.tick(n, 100.5, 0.10)
        self.assertIsNone(n._rejoin_hi_since)
        self.assertIsNone(self.tick(n, 101.2, 0.40))
        self.assertEqual(n.rejoin_state, 'off')


class ArmedFromTheStart(unittest.TestCase):
    def test_a_car_that_starts_off_the_path_recovers_as_soon_as_it_persists(self):
        n = HandoverAlwaysHappens().node(rejoin_state='off', rejoin_armed=True,
                                         rejoin_trigger_hold_s=1.0, _rejoin_hi_since=None,
                                         last_cmd=(1.0, 0.0),
                                         rejoin_pick_target=lambda *a, **k: (3, 1.0, 0.1))
        rn.RaceNodeReal.rejoin_tick(n, 100.0, (0., 0., 0.), 0.9, False, 0.0)
        out = rn.RaceNodeReal.rejoin_tick(n, 101.1, (0., 0., 0.), 0.9, False, 0.0)
        self.assertEqual(n.rejoin_state, 'forward')
        self.assertTrue(out['reachable'])

    def test_a_blocked_plan_off_the_path_recovers_at_once(self):
        n = HandoverAlwaysHappens().node(rejoin_state='off', rejoin_armed=True,
                                         rejoin_trigger_hold_s=1.0, _rejoin_hi_since=None,
                                         rejoin_pick_target=lambda *a, **k: (3, 1.0, 0.1))
        out = rn.RaceNodeReal.rejoin_tick(n, 100.0, (0., 0., 0.), 1.4, True, 0.0)
        self.assertEqual(n.rejoin_state, 'forward')
        self.assertTrue(out['reachable'])

    def test_the_node_arms_the_recovery_when_it_initialises(self):
        src = (RACE / 'race_node_real.py').read_text()
        self.assertIn('self.rejoin_armed = True', src)
        self.assertNotIn("if mag < self.rejoin_clear:\n                self.rejoin_armed = True",
                         src)


class ConfigValues(unittest.TestCase):
    def test_both_configs_hand_over_in_half_a_second(self):
        for name, cfg in (('PRO', CFG), ('LIMO1', CFG1)):
            rj = cfg['race']['obs2']['rejoin']
            self.assertEqual(rj['handover_after_s'], 0.5, name)
            self.assertEqual(rj['block_handover_s'], 0.5, name)
            self.assertEqual(rj['trigger_hold_s'], 1.0, name)
            self.assertEqual(rj['trigger_lat_err_m'], 0.35, name)

    def test_the_guard_margins_are_untouched(self):
        for name, cfg in (('PRO', CFG), ('LIMO1', CFG1)):
            o2 = cfg['race']['obs2']
            self.assertEqual(o2['frenet']['obs_clear_m'], [0.20, 0.12, 0.06], name)
            self.assertEqual(o2['frenet']['wall_clear_m'], [0.05, 0.03, 0.02], name)
            self.assertEqual(o2['dynamic']['clear_min_m'], 0.18, name)
            self.assertEqual(o2['rejoin']['obstacle_clear_m'], 0.10, name)
            self.assertEqual(cfg['limits']['speed_max_mps'], 1.0, name)


if __name__ == '__main__':
    unittest.main()
