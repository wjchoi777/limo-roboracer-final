#!/usr/bin/env python3
"""A plan blocked for seconds clears the runtime static tracks once and replans.

Static tracks are remembered without a time limit on purpose: a box that was
seen once is still there. But a ghost from one bad frame, or a rival's shadow,
then blocks the corridor for the rest of the run. After blocked_reset_after_s
the runtime tracks are dropped and the next scan rebuilds them in three hits
(~0.3 s), so a real obstacle comes straight back. Obstacles that came from the
map are never dropped.
"""
from pathlib import Path
import sys
import types
import unittest

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag')]
import race_node_real as rn

CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
CFG1 = yaml.safe_load((RACE.parent / 'config/default_LIMO1.yaml').read_text())


def node(**kw):
    n = types.SimpleNamespace(
        treset_after_s=3.0, treset_grace_s=2.0, treset_max=3,
        treset_requested=False, treset_events=0, treset_last=0.0,
        bcreep_blocked_since=None, logs=[])
    n.log = n.logs.append
    for k, v in kw.items():
        setattr(n, k, v)
    return n


def tick(n, now, reasons=('blocked',)):
    return rn.RaceNodeReal.blocked_reset_tick(n, now, list(reasons))


class TheTimer(unittest.TestCase):
    def test_nothing_happens_before_the_wait(self):
        n = node(bcreep_blocked_since=100.0)
        tick(n, 102.9)
        self.assertFalse(n.treset_requested)
        self.assertEqual(n.treset_events, 0)

    def test_after_the_wait_it_asks_for_one_reset(self):
        n = node(bcreep_blocked_since=100.0)
        tick(n, 103.1)
        self.assertTrue(n.treset_requested)
        self.assertEqual(n.treset_events, 1)
        self.assertTrue(any('정적 트랙' in m for m in n.logs))

    def test_it_does_not_ask_again_inside_the_grace(self):
        n = node(bcreep_blocked_since=100.0)
        tick(n, 103.1)
        n.treset_requested = False
        tick(n, 104.0)
        self.assertFalse(n.treset_requested)
        tick(n, 105.2)
        self.assertTrue(n.treset_requested)
        self.assertEqual(n.treset_events, 2)

    def test_it_gives_up_after_the_cap(self):
        n = node(bcreep_blocked_since=100.0)
        for k, t in enumerate((103.1, 105.2, 107.3, 109.4)):
            n.treset_requested = False
            tick(n, t)
        self.assertEqual(n.treset_events, 3)
        self.assertFalse(n.treset_requested)

    def test_a_clear_plan_resets_the_count(self):
        n = node(bcreep_blocked_since=100.0)
        tick(n, 103.1)
        n.treset_requested = False
        n.bcreep_blocked_since = None
        tick(n, 104.0, reasons=())
        self.assertEqual(n.treset_events, 0)

    def test_other_stop_reasons_never_trigger_it(self):
        for reason in ('dynamic_stop', 'scan_stale', 'estop', 'localization_untrusted'):
            n = node(bcreep_blocked_since=100.0)
            tick(n, 110.0, reasons=('blocked', reason))
            self.assertFalse(n.treset_requested, reason)

    def test_the_switch_turns_it_off(self):
        n = node(bcreep_blocked_since=100.0, treset_after_s=0.0)
        tick(n, 110.0)
        self.assertFalse(n.treset_requested)


class TheReset(unittest.TestCase):
    def tracker(self):
        T = types.SimpleNamespace
        tr = T(tracks=[
            # a box that never moved: this is what the reset is for
            T(confirmed=True, static=True, displacement=0.01, motion_hint=False, id=1),
            # a moving rival
            T(confirmed=True, static=False, displacement=0.5, motion_hint=True, id=2),
            # not confirmed yet
            T(confirmed=False, static=True, displacement=0.0, motion_hint=False, id=3),
            # a rival that drove and is standing still: never forget a car
            T(confirmed=True, static=True, displacement=4.0, motion_hint=False, id=4)])
        return tr

    def test_it_drops_confirmed_static_tracks_only(self):
        tr = self.tracker()
        planner = types.SimpleNamespace(sweeps=[{'n': 3}], blocked_since=1.0)
        n = node(tracker=tr, planner=planner, treset_requested=True)
        rn.RaceNodeReal.apply_track_reset(n)
        self.assertEqual([t.id for t in tr.tracks], [2, 3, 4])
        self.assertEqual(planner.sweeps, [])
        self.assertFalse(n.treset_requested)

    def test_it_is_a_no_op_without_a_request(self):
        tr = self.tracker()
        n = node(tracker=tr, planner=types.SimpleNamespace(sweeps=[1], blocked_since=None))
        rn.RaceNodeReal.apply_track_reset(n)
        self.assertEqual([t.id for t in tr.tracks], [1, 2, 3, 4])

    def test_the_mapped_obstacles_are_never_touched(self):
        src = (RACE / 'race_node_real.py').read_text()
        body = src[src.index('def apply_track_reset'):src.index('def blocked_reset_tick')]
        self.assertNotIn('mapped_obstacles', body)
        self.assertNotIn('MappedObstacles', body)


class ACarIsNeverForgotten(unittest.TestCase):
    def test_the_rule_is_the_same_one_the_creep_uses(self):
        T = types.SimpleNamespace
        self.assertTrue(rn.track_has_moved(T(static=False, displacement=0.0,
                                             motion_hint=False)))
        self.assertTrue(rn.track_has_moved(T(static=True, displacement=0.5,
                                             motion_hint=False)))
        self.assertTrue(rn.track_has_moved(T(static=True, displacement=0.0,
                                             motion_hint=True)))
        self.assertFalse(rn.track_has_moved(T(static=True, displacement=0.1,
                                              motion_hint=False)))

    def test_a_rival_that_stopped_in_front_keeps_its_gate(self):
        # Measured: forgetting it let the car close to the dynamic guard's
        # 0.18 m instead of the planner's gate, i.e. it crept up behind a car.
        T = types.SimpleNamespace
        tr = T(tracks=[T(confirmed=True, static=True, displacement=3.0,
                         motion_hint=False, id=9)])
        n = node(tracker=tr, planner=types.SimpleNamespace(sweeps=[], blocked_since=None),
                 treset_requested=True)
        rn.RaceNodeReal.apply_track_reset(n)
        self.assertEqual([t.id for t in tr.tracks], [9])


class ClearAlsoResets(unittest.TestCase):
    src = (RACE / 'race_node_real.py').read_text()

    def test_releasing_the_estop_asks_for_the_same_reset(self):
        body = self.src[self.src.index('def set_estop'):self.src.index('def on_estop')]
        self.assertIn('treset_requested = True', body)

    def test_the_scan_applies_it_before_tracking(self):
        body = self.src[self.src.index('def process_scan'):self.src.index('self.tracker.step(')]
        self.assertIn('self.apply_track_reset()', body)


class ConfigValues(unittest.TestCase):
    def test_both_configs_carry_the_reset(self):
        for name, cfg in (('PRO', CFG), ('LIMO1', CFG1)):
            tk = cfg['race']['obs2']['track']
            self.assertEqual(tk['blocked_reset_after_s'], 3.0, name)
            self.assertEqual(tk['blocked_reset_grace_s'], 2.0, name)
            self.assertEqual(tk['blocked_reset_max'], 3, name)
            self.assertEqual(tk['static_max_remembered'], 4, name)


if __name__ == '__main__':
    unittest.main()
