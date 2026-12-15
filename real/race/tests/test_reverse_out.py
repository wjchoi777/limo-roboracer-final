#!/usr/bin/env python3
"""A car wedged nose-first backs out a short way, and only when nothing is behind."""
import math
from pathlib import Path
import sys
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


class CreepThatDrivesOffThePath(unittest.TestCase):
    def creeper(self, **kw):
        import test_blocked_creep as tbc
        path = circle_path()
        n = tbc.node(bcreep_diverge_m=0.12, path_xy=path['path_xy'],
                     path_normals=path['path_normals'], nearest_idx=100, **kw)
        return n, path, tbc

    def at(self, path, lat):
        x, y = path['path_xy'][100] + path['path_normals'][100] * lat
        return (float(x), float(y), float(path['path_heading'][100]))

    def test_it_stops_once_it_has_drifted_twelve_centimetres_further_off(self):
        n, path, tbc = self.creeper()
        tbc.tick(n, 100.0, pose=self.at(path, 0.37))
        v, reasons = tbc.tick(n, 101.1, pose=self.at(path, 0.37))
        self.assertAlmostEqual(v, 0.1)
        v, reasons = tbc.tick(n, 102.0, pose=self.at(path, 0.45))
        self.assertAlmostEqual(v, 0.1)
        v, reasons = tbc.tick(n, 103.0, pose=self.at(path, 0.50))
        self.assertEqual(v, 0.0)
        self.assertIn('creep_diverging', reasons)
        v, reasons = tbc.tick(n, 104.0, pose=self.at(path, 0.50))
        self.assertIn('creep_diverging', reasons)

    def test_a_creep_coming_back_towards_the_path_is_fine(self):
        n, path, tbc = self.creeper()
        tbc.tick(n, 100.0, pose=self.at(path, 0.40))
        tbc.tick(n, 101.1, pose=self.at(path, 0.40))
        v, reasons = tbc.tick(n, 103.0, pose=self.at(path, 0.20))
        self.assertAlmostEqual(v, 0.1)
        self.assertEqual(reasons, [])

    def test_a_clear_plan_resets_it(self):
        n, path, tbc = self.creeper()
        tbc.tick(n, 100.0, pose=self.at(path, 0.37))
        tbc.tick(n, 101.1, pose=self.at(path, 0.37))
        tbc.tick(n, 103.0, pose=self.at(path, 0.55))
        self.assertTrue(n.bcreep_diverged)
        tbc.tick(n, 103.5, pose=self.at(path, 0.55), reasons=())
        self.assertFalse(n.bcreep_diverged)

    def test_a_diverged_creep_hands_over_to_the_reverse_even_with_room_ahead(self):
        n, path = node()
        p = pose_on(path, 100)
        s = snap(wall_ahead(p, gap=0.9))
        r = ('blocked', 'creep_diverging')
        tick(n, 100.0, p, s, reasons=r)
        v, _, reasons = tick(n, 102.1, p, s, reasons=r)
        self.assertAlmostEqual(v, -0.15)
        self.assertEqual(reasons, ['reversing'])

    def test_pro_config(self):
        self.assertEqual(BC['diverge_m'], 0.12)


if __name__ == '__main__':
    unittest.main()
