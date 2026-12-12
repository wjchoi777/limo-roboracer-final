#!/usr/bin/env python3
"""C6: a plan that found nothing may creep forward, but only the guard and the
raw scan decide whether that creep is allowed."""
import math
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


class ForwardScanClear(unittest.TestCase):
    def clear(self, pts, pose=(0.0, 0.0, 0.0), half=0.16, front=0.161):
        return rn.forward_scan_clear(pose, np.asarray(pts, dtype=float).reshape(-1, 2),
                                     half, front)

    def test_an_empty_corridor_reports_the_reach(self):
        self.assertEqual(self.clear([[-1.0, 0.0]]), 3.0)

    def test_no_scan_is_not_a_clearance(self):
        self.assertIsNone(self.clear([]))
        self.assertIsNone(rn.forward_scan_clear(None, np.zeros((3, 2)), 0.16, 0.16))

    def test_a_point_ahead_is_measured_from_the_bumper(self):
        self.assertAlmostEqual(self.clear([[1.0, 0.0]]), 1.0 - 0.161, places=6)

    def test_points_beside_the_corridor_do_not_count(self):
        self.assertEqual(self.clear([[1.0, 0.5]]), 3.0)
        self.assertAlmostEqual(self.clear([[1.0, 0.15]]), 1.0 - 0.161, places=6)

    def test_it_follows_the_heading_not_the_map_axes(self):
        pose = (0.0, 0.0, math.pi / 2)
        self.assertAlmostEqual(
            rn.forward_scan_clear(pose, np.array([[0.0, 1.0]]), 0.16, 0.161),
            1.0 - 0.161, places=6)
        self.assertEqual(rn.forward_scan_clear(pose, np.array([[1.0, 0.0]]), 0.16, 0.161), 3.0)

    def test_a_point_on_the_bumper_is_zero_not_negative(self):
        self.assertEqual(self.clear([[0.1, 0.0]]), 0.0)


def node(**kw):
    n = types.SimpleNamespace(
        bcreep_enable=True, bcreep_after_s=1.0, bcreep_speed=0.1,
        bcreep_scan_clear=0.30, bcreep_max_s=10.0, bcreep_progress_m=0.15,
        bcreep_vehicle_skip=True, bcreep_vehicle_moved_s=5.0,
        bcreep_vehicle_range=2.0, bcreep_vehicle_size=0.30,
        bcreep_blocked_since=None, bcreep_since=None, bcreep_from=None,
        bcreep_gave_up=False, bcreep_active=False, bcreep_events=0,
        bcreep_seconds=0.0, bcreep_refused={}, bcreep_min_obs_clear=float('inf'),
        bcreep_min_scan_clear=float('inf'), bcreep_last_log=0.0,
        bcreep_scan_clear_now=None, estop=False, halted=False, body_half=0.155,
        body_len=0.322, speed_max=1.0, tick_dt=0.033, logs=[])
    n.log = n.logs.append
    n.bcreep_refuse = lambda key: rn.RaceNodeReal.bcreep_refuse(n, key)
    for k, v in kw.items():
        setattr(n, k, v)
    return n


def snap(pts):
    return types.SimpleNamespace(scan_pts=np.asarray(pts, dtype=float).reshape(-1, 2),
                                 vehicles=())


def tick(n, now, pose=(0.0, 0.0, 0.0), pts=((5.0, 0.0),), v=0.0, reasons=('blocked',)):
    return rn.RaceNodeReal.blocked_creep_tick(n, now, pose, snap(pts), v, list(reasons))


class OnlyAPlanThatFoundNothing(unittest.TestCase):
    def test_it_waits_the_hold_time_first(self):
        n = node()
        self.assertEqual(tick(n, 100.0), (0.0, ['blocked']))
        self.assertFalse(n.bcreep_active)
        self.assertEqual(tick(n, 100.5), (0.0, ['blocked']))
        v, reasons = tick(n, 101.1)
        self.assertAlmostEqual(v, 0.1)
        self.assertEqual(reasons, [])
        self.assertTrue(n.bcreep_active)
        self.assertEqual(n.bcreep_events, 1)

    def test_no_plan_counts_too(self):
        n = node()
        tick(n, 100.0, reasons=('no_plan',))
        v, _ = tick(n, 101.1, reasons=('blocked', 'no_plan'))
        self.assertAlmostEqual(v, 0.1)

    def test_any_other_reason_keeps_the_car_stopped(self):
        for reason in ('dynamic_stop', 'scan_stale', 'sensor_stale', 'plan_stale',
                       'estop', 'halted', 'nonfinite_input', 'localization_untrusted'):
            n = node()
            tick(n, 100.0, reasons=('blocked', reason))
            v, reasons = tick(n, 101.1, reasons=('blocked', reason))
            self.assertEqual(v, 0.0, reason)
            self.assertFalse(n.bcreep_active, reason)

    def test_an_estop_or_halt_never_creeps(self):
        for kw in (dict(estop=True), dict(halted=True)):
            n = node(**kw)
            tick(n, 100.0)
            v, _ = tick(n, 101.1)
            self.assertEqual(v, 0.0)
            self.assertFalse(n.bcreep_active)

    def test_a_cleared_plan_resets_the_timer(self):
        n = node()
        tick(n, 100.0)
        tick(n, 100.5, reasons=())
        self.assertIsNone(n.bcreep_blocked_since)
        self.assertEqual(tick(n, 101.1)[0], 0.0)

    def test_the_switch_turns_it_off(self):
        n = node(bcreep_enable=False)
        tick(n, 100.0)
        self.assertEqual(tick(n, 101.1), (0.0, ['blocked']))


class TheScanHasTheVeto(unittest.TestCase):
    def test_an_obstacle_inside_the_margin_refuses_the_creep(self):
        n = node()
        tick(n, 100.0)
        v, reasons = tick(n, 101.1, pts=((0.4, 0.0),))
        self.assertEqual(v, 0.0)
        self.assertIn('creep_scan_blocked', reasons)
        self.assertEqual(n.bcreep_refused['scan_clear'], 1)

    def test_exactly_the_limit_is_allowed(self):
        n = node()
        tick(n, 100.0)
        v, _ = tick(n, 101.1, pts=((0.161 + 0.30, 0.0),))
        self.assertAlmostEqual(v, 0.1)

    def test_no_scan_means_no_creep(self):
        n = node()
        tick(n, 100.0)
        v, reasons = tick(n, 101.1, pts=())
        self.assertEqual(v, 0.0)
        self.assertIn('creep_no_scan', reasons)

    def test_the_smallest_clearance_seen_is_recorded(self):
        n = node()
        tick(n, 100.0)
        tick(n, 101.1, pts=((1.0, 0.0),))
        tick(n, 101.2, pts=((0.6, 0.0),))
        self.assertAlmostEqual(n.bcreep_min_scan_clear, 0.6 - 0.161, places=6)


class TheCreepGoesWhereItLooked(unittest.TestCase):
    src = (RACE / 'race_node_real.py').read_text()

    def test_the_creep_drives_straight_not_at_the_path(self):
        body = self.src[self.src.index('kappa = kappa_pp + self.lat_i'):]
        body = body[:body.index('self.kappa_prev = kappa')]
        self.assertIn('if self.bcreep_active:', body)
        self.assertIn('kappa = 0.', body)
        self.assertLess(body.index('if self.bcreep_active:'),
                        body.index('max_step = self.kappa_rate'))


class ItGivesUpWithoutProgress(unittest.TestCase):
    def test_ten_seconds_without_moving_stops_for_good(self):
        n = node()
        tick(n, 100.0)
        tick(n, 101.1)
        v, reasons = tick(n, 111.2)
        self.assertEqual(v, 0.0)
        self.assertIn('creep_given_up', reasons)
        self.assertTrue(any('정지 유지' in m for m in n.logs))
        self.assertEqual(tick(n, 112.0)[1], ['blocked', 'creep_given_up'])

    def test_progress_keeps_it_creeping(self):
        n = node()
        tick(n, 100.0)
        tick(n, 101.1)
        v, reasons = tick(n, 111.2, pose=(0.5, 0.0, 0.0))
        self.assertAlmostEqual(v, 0.1)
        self.assertEqual(reasons, [])

    def test_a_creep_that_keeps_moving_is_measured_in_windows(self):
        n = node()
        tick(n, 100.0)
        tick(n, 101.1)
        # moved 0.5 m in the first window: keep going, but from here
        v, reasons = tick(n, 111.2, pose=(0.5, 0.0, 0.0))
        self.assertAlmostEqual(v, 0.1)
        self.assertEqual(n.bcreep_since, 111.2)
        self.assertEqual(n.bcreep_from, (0.5, 0.0))
        # then it stops making progress: give up at the end of the next window
        v, reasons = tick(n, 121.3, pose=(0.55, 0.0, 0.0))
        self.assertEqual(v, 0.0)
        self.assertIn('creep_given_up', reasons)

    def test_a_clear_plan_lets_it_try_again_later(self):
        n = node()
        tick(n, 100.0)
        tick(n, 101.1)
        tick(n, 111.2)
        tick(n, 111.5, reasons=())
        tick(n, 112.0)
        v, _ = tick(n, 113.1)
        self.assertAlmostEqual(v, 0.1)


class WiringAndLimits(unittest.TestCase):
    src = (RACE / 'race_node_real.py').read_text()

    def test_the_final_guard_runs_on_a_creep_command(self):
        self.assertIn('rejoining or self.bcreep_active', self.src)

    def test_the_creep_is_judged_against_the_scan_obstacles_with_its_margin(self):
        self.assertIn('pts = snap.obs_pts if len(snap.obs_pts) else mapped_near', self.src)
        self.assertIn('if oc < self.rejoin_obs_margin:', self.src)

    def test_the_guard_names_the_creep_when_it_refuses(self):
        self.assertIn("'blocked_creep' if self.bcreep_active else", self.src)

    def test_the_report_carries_the_count_and_the_clearances(self):
        for key in ("'blocked_creep': {", "'events': getattr(node, 'bcreep_events', 0)",
                    "'min_obs_clear'", "'min_scan_clear'", "'gave_up'"):
            self.assertIn(key, self.src)

    def test_both_configs_carry_the_approved_values(self):
        for name, cfg in (('PRO', CFG), ('LIMO1', CFG1)):
            bc = cfg['race']['obs2']['blocked_creep']
            self.assertEqual(bc['enable'], 1, name)
            self.assertEqual(bc['after_s'], 1.0, name)
            self.assertEqual(bc['speed_mps'], 0.1, name)
            self.assertEqual(bc['scan_clear_m'], 0.30, name)
            self.assertEqual(bc['max_s'], 10.0, name)

    def test_the_creep_never_exceeds_the_speed_limit_and_never_reverses(self):
        n = node(speed_max=0.05)
        tick(n, 100.0)
        v, _ = tick(n, 101.1)
        self.assertEqual(v, 0.05)
        self.assertGreater(v, 0.0)


if __name__ == '__main__':
    unittest.main()
