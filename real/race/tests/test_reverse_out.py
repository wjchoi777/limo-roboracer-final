#!/usr/bin/env python3
"""A car wedged nose-first backs out a short way, and only when nothing is behind."""
import math
from pathlib import Path
import sys
import threading
import types
import unittest

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag'), str(RACE / 'tests')]
import race_node_real as rn
from test_safety import circle_path, make_checker

CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
BC = CFG['race']['obs2']['blocked_creep']


def node(**kw):
    path = circle_path()
    n = types.SimpleNamespace(
        rev_enable=True, rev_after_s=2.0, rev_speed=0.15, rev_dist=0.5, rev_timeout=5.0,
        rev_front_m=0.45, rev_track_m=1.5, rev_obs_need=0.08, rev_wall_floor=0.05,
        rev_max=2, rev_window_s=30.0, rev_since=None, rev_t0=None, rev_from=None,
        rev_times=[], rev_events=0, rev_refused={}, estop=False, halted=False,
        finished=False, started=True, v_meas=0.0, body_half=0.155, body_len=0.322,
        checker=make_checker(path), logs=[])
    n.log = n.logs.append
    n.reverse_objects = lambda snap: rn.RaceNodeReal.reverse_objects(n, snap)
    for k, v in kw.items():
        setattr(n, k, v)
    return n, path


def pose_on(path, i):
    x, y = path['path_xy'][i]
    return (float(x), float(y), float(path['path_heading'][i]))


def wall_ahead(pose, gap=0.30):
    c, sn = math.cos(pose[2]), math.sin(pose[2])
    d = 0.161 + gap
    return np.array([[pose[0] + c * d - sn * w, pose[1] + sn * d + c * w]
                     for w in np.linspace(-0.3, 0.3, 13)])


def snap(pts, vehicles=(), dyn=()):
    return types.SimpleNamespace(scan_pts=np.asarray(pts, float).reshape(-1, 2),
                                 vehicles=tuple(vehicles), dynamic_obstacles=tuple(dyn))


def tick(n, now, pose, sn, reasons=('blocked', 'creep_scan_blocked')):
    return rn.RaceNodeReal.reverse_tick(n, now, pose, sn, 0.0, 0.0, list(reasons))


class WedgedNoseFirst(unittest.TestCase):
    def test_it_backs_out_after_two_seconds_then_stops_at_half_a_metre(self):
        n, path = node()
        p = pose_on(path, 100)
        s = snap(wall_ahead(p))
        self.assertEqual(tick(n, 100.0, p, s)[0], 0.0)
        self.assertEqual(tick(n, 101.9, p, s)[0], 0.0)
        v, k, reasons = tick(n, 102.1, p, s)
        self.assertAlmostEqual(v, -0.15)
        self.assertEqual(k, 0.0)
        self.assertEqual(reasons, ['reversing'])
        c, sn_ = math.cos(p[2]), math.sin(p[2])
        mid = (p[0] - c * 0.3, p[1] - sn_ * 0.3, p[2])
        self.assertAlmostEqual(tick(n, 104.0, mid, s)[0], -0.15)
        end = (p[0] - c * 0.52, p[1] - sn_ * 0.52, p[2])
        v, k, reasons = tick(n, 105.6, end, s)
        self.assertEqual(v, 0.0)
        self.assertIn('reverse_done', reasons)
        self.assertEqual(n.rev_events, 1)

    def test_a_clear_road_ahead_never_reverses(self):
        n, path = node()
        p = pose_on(path, 100)
        s = snap(wall_ahead(p, gap=1.2))
        for t in (100.0, 103.0, 106.0):
            self.assertEqual(tick(n, t, p, s)[0], 0.0)

    def test_waiting_behind_a_car_or_on_bad_sensors_never_reverses(self):
        n, path = node()
        p = pose_on(path, 100)
        s = snap(wall_ahead(p))
        for extra in ('dynamic_stop', 'sensor_stale', 'localization_untrusted'):
            n.rev_since = None
            for t in (100.0, 103.0):
                self.assertEqual(tick(n, t, p, s, reasons=('blocked', extra))[0], 0.0, extra)

    def test_a_rolling_car_is_not_wedged(self):
        n, path = node(v_meas=0.2)
        p = pose_on(path, 100)
        s = snap(wall_ahead(p))
        for t in (100.0, 103.0):
            self.assertEqual(tick(n, t, p, s)[0], 0.0)

    def test_a_car_tracked_behind_us_vetoes_it(self):
        n, path = node()
        p = pose_on(path, 100)
        c, sn_ = math.cos(p[2]), math.sin(p[2])
        behind = (p[0] - c * 1.0, p[1] - sn_ * 1.0, 0.4, 0.0)
        s = snap(wall_ahead(p), vehicles=[behind])
        tick(n, 100.0, p, s)
        v, _, reasons = tick(n, 102.5, p, s)
        self.assertEqual(v, 0.0)
        self.assertIn('reverse_object_behind', reasons)

    def test_a_scan_point_behind_vetoes_it(self):
        n, path = node()
        p = pose_on(path, 100)
        c, sn_ = math.cos(p[2]), math.sin(p[2])
        back = np.array([[p[0] - c * 0.45, p[1] - sn_ * 0.45]])
        s = snap(np.vstack([wall_ahead(p), back]))
        tick(n, 100.0, p, s)
        v, _, reasons = tick(n, 102.5, p, s)
        self.assertEqual(v, 0.0)
        self.assertIn('reverse_scan_behind', reasons)

    def test_something_appearing_behind_mid_reverse_stops_it(self):
        n, path = node()
        p = pose_on(path, 100)
        s = snap(wall_ahead(p))
        tick(n, 100.0, p, s)
        self.assertAlmostEqual(tick(n, 102.1, p, s)[0], -0.15)
        c, sn_ = math.cos(p[2]), math.sin(p[2])
        s2 = snap(wall_ahead(p), dyn=[(p[0] - c * 0.8, p[1] - sn_ * 0.8, 0, 0, 0.2, 0, 0)])
        v, _, reasons = tick(n, 102.5, p, s2)
        self.assertEqual(v, 0.0)
        self.assertIn('reverse_object_behind', reasons)

    def test_a_new_stop_reason_mid_reverse_stops_it(self):
        for extra in ('sensor_stale', 'dynamic_stop', 'localization_untrusted'):
            n, path = node()
            p = pose_on(path, 100)
            s = snap(wall_ahead(p))
            tick(n, 100.0, p, s)
            tick(n, 102.1, p, s)
            v, _, reasons = tick(n, 102.3, p, s, reasons=('blocked', extra))
            self.assertEqual(v, 0.0, extra)
            self.assertIn('reverse_aborted', reasons)

    def test_two_per_thirty_seconds_at_most(self):
        n, path = node()
        p = pose_on(path, 100)
        s = snap(wall_ahead(p))
        c, sn_ = math.cos(p[2]), math.sin(p[2])
        end = (p[0] - c * 0.52, p[1] - sn_ * 0.52, p[2])
        t = 100.0
        for _ in range(2):
            tick(n, t, p, s)
            self.assertAlmostEqual(tick(n, t + 2.1, p, s)[0], -0.15)
            tick(n, t + 3.0, end, s)
            t += 4.0
        tick(n, t, p, s)
        v, _, reasons = tick(n, t + 2.1, p, s)
        self.assertEqual(v, 0.0)
        self.assertIn('reverse_budget', reasons)

    def test_estop_cancels_a_reverse_in_progress(self):
        n, path = node()
        p = pose_on(path, 100)
        s = snap(wall_ahead(p))
        tick(n, 100.0, p, s)
        tick(n, 102.1, p, s)
        n.estop = True
        self.assertEqual(tick(n, 102.3, p, s)[0], 0.0)
        self.assertIsNone(n.rev_t0)

    def test_switched_off_by_default_on_pro_on(self):
        n, path = node(rev_enable=False)
        p = pose_on(path, 100)
        s = snap(wall_ahead(p))
        for t in (100.0, 103.0):
            self.assertEqual(tick(n, t, p, s)[0], 0.0)
        self.assertEqual(BC['reverse_enable'], 1)
        limo1 = yaml.safe_load((RACE.parent / 'config/default_LIMO1.yaml').read_text())
        self.assertNotIn('reverse_enable', limo1['race']['obs2']['blocked_creep'])


class RecoveryThatDrivesOffThePath(unittest.TestCase):
    def guard(self, **kw):
        n = types.SimpleNamespace(recov_diverge_m=0.12, recov_lat0=None, recov_diverged=False,
                                  recov_clear_since=None, recov_events=0, bcreep_active=False,
                                  logs=[])
        n.log = n.logs.append
        for k, v in kw.items():
            setattr(n, k, v)
        return n

    def g(self, n, now, lat, rejoining=False, v=0.3, reasons=()):
        return rn.RaceNodeReal.recovery_guard(n, now, lat, rejoining, v, 0.5, list(reasons))

    def test_rejoin_and_creep_alternating_share_one_baseline(self):
        n = self.guard()
        self.assertAlmostEqual(self.g(n, 100.0, 0.37, rejoining=True)[0], 0.3)
        self.assertAlmostEqual(self.g(n, 101.0, 0.42, v=0.1, reasons=('blocked',))[0], 0.1)
        self.assertAlmostEqual(self.g(n, 102.0, 0.46, rejoining=True)[0], 0.3)
        v, k, reasons = self.g(n, 103.0, 0.50, v=0.1, reasons=('blocked',))
        self.assertEqual((v, k), (0.0, 0.0))
        self.assertIn('recovery_diverging', reasons)
        self.assertEqual(n.recov_events, 1)
        v, _, reasons = self.g(n, 103.5, 0.48, rejoining=True)
        self.assertEqual(v, 0.0)
        self.assertIn('recovery_diverging', reasons)

    def test_recovery_that_closes_on_the_path_is_left_alone(self):
        n = self.guard()
        self.g(n, 100.0, 0.50, rejoining=True)
        for t, lat in ((101.0, 0.40), (102.0, 0.30), (103.0, 0.20)):
            self.assertAlmostEqual(self.g(n, t, lat, rejoining=True)[0], 0.3)

    def test_a_second_of_normal_driving_ends_the_episode(self):
        n = self.guard()
        self.g(n, 100.0, 0.37, rejoining=True)
        self.g(n, 101.0, 0.55, rejoining=True)
        self.assertTrue(n.recov_diverged)
        self.assertAlmostEqual(self.g(n, 101.2, 0.55, v=0.8)[0], 0.8)
        self.g(n, 102.3, 0.40, v=0.8)
        self.assertIsNone(n.recov_lat0)
        self.assertFalse(n.recov_diverged)

    def test_normal_driving_is_never_touched(self):
        n = self.guard()
        for t, lat in ((100.0, 0.0), (101.0, 0.3), (102.0, 0.6)):
            self.assertEqual(self.g(n, t, lat, v=0.8), (0.8, 0.5, []))

    def test_without_the_setting_it_does_nothing(self):
        n = self.guard(recov_diverge_m=float('inf'))
        self.g(n, 100.0, 0.37, rejoining=True)
        self.assertAlmostEqual(self.g(n, 101.0, 0.9, rejoining=True)[0], 0.3)

    def trip(self, n):
        self.g(n, 100.0, 0.37, rejoining=True)
        v, _, reasons = self.g(n, 101.0, 0.55, rejoining=True)
        self.assertEqual(v, 0.0)
        self.assertIn('recovery_diverging', reasons)

    def test_three_seconds_standing_still_lifts_the_hold_from_where_the_car_is(self):
        n = self.guard(recov_release_s=3.0, v_meas=0.0)
        self.trip(n)
        self.assertEqual(self.g(n, 103.9, 0.55, rejoining=True)[0], 0.0)
        v, _, reasons = self.g(n, 104.0, 0.55, rejoining=True)
        self.assertAlmostEqual(v, 0.3)
        self.assertNotIn('recovery_diverging', reasons)
        self.assertFalse(n.recov_diverged)
        self.assertAlmostEqual(n.recov_lat0, 0.55)
        self.assertEqual(n.recov_releases, 1)

    def test_after_the_lift_a_further_drift_holds_again(self):
        n = self.guard(recov_release_s=3.0, v_meas=0.0)
        self.trip(n)
        self.g(n, 104.0, 0.55, rejoining=True)
        self.assertAlmostEqual(self.g(n, 104.5, 0.60, rejoining=True)[0], 0.3)
        v, _, reasons = self.g(n, 105.0, 0.70, rejoining=True)
        self.assertEqual(v, 0.0)
        self.assertIn('recovery_diverging', reasons)
        self.assertEqual(n.recov_events, 2)

    def test_a_moving_car_keeps_the_hold(self):
        n = self.guard(recov_release_s=3.0, v_meas=-0.12)
        self.trip(n)
        for t in (102.0, 104.0, 106.0):
            self.assertEqual(self.g(n, t, 0.55, rejoining=True)[0], 0.0)
        self.assertTrue(n.recov_diverged)

    def test_without_the_release_setting_the_hold_stays(self):
        n = self.guard(v_meas=0.0)
        self.trip(n)
        self.assertEqual(self.g(n, 200.0, 0.55, rejoining=True)[0], 0.0)

    def test_an_estop_clears_the_hold_so_the_remote_alone_can_restart(self):
        n, _ = node()
        n.recov_lat0, n.recov_diverged, n.recov_still_since = 0.37, True, 5.0
        n.started, n.estop = True, False
        n.out_lock = threading.Lock()
        n.kappa_prev = n.lat_i = 0.0
        n.last_ctl = None
        n.rc_resume_armed = True
        n._publish_twist = lambda v, w: None
        rn.RaceNodeReal.set_estop(n, True, source='리모컨')
        self.assertTrue(n.estop)
        self.assertIsNone(n.recov_lat0)
        self.assertFalse(n.recov_diverged)
        self.assertIsNone(n.recov_still_since)

    def test_the_pro_config_lifts_after_three_seconds(self):
        self.assertEqual(float(BC['diverge_release_s']), 3.0)

    def test_a_diverged_recovery_hands_over_to_the_reverse_even_with_room_ahead(self):
        n, path = node()
        p = pose_on(path, 100)
        s = snap(wall_ahead(p, gap=0.9))
        r = ('recovery_diverging',)
        tick(n, 100.0, p, s, reasons=r)
        v, _, reasons = tick(n, 102.1, p, s, reasons=r)
        self.assertAlmostEqual(v, -0.15)
        self.assertEqual(reasons, ['reversing'])

    def test_a_finished_reverse_starts_a_fresh_baseline(self):
        n, path = node(recov_lat0=0.37, recov_diverged=True)
        p = pose_on(path, 100)
        s = snap(wall_ahead(p, gap=0.9))
        r = ('blocked', 'recovery_diverging')
        tick(n, 100.0, p, s, reasons=r)
        tick(n, 102.1, p, s, reasons=r)
        c, sn_ = math.cos(p[2]), math.sin(p[2])
        tick(n, 106.0, (p[0] - c * 0.52, p[1] - sn_ * 0.52, p[2]), s, reasons=r)
        self.assertIsNone(n.recov_lat0)
        self.assertFalse(n.recov_diverged)

    def test_pro_config(self):
        self.assertEqual(BC['diverge_m'], 0.12)

if __name__ == '__main__':
    unittest.main()
