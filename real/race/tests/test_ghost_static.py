#!/usr/bin/env python3
"""Wrongly detected stationary tracks must expire; real obstacles must not."""
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE)]
import obstacles as ob

CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
TRACK_CFG = CFG['race']['obs2']['track']
BEAMS, ANGLE_MIN, ANGLE_STEP = 249, -1.9199, 0.015438
BLOCKED = (60, 61, 62)


def real_angles():
    return ANGLE_MIN + np.arange(BEAMS) * ANGLE_STEP


def real_ranges(value=4.0, dropout=0.14, seed=0):
    rng = np.random.default_rng(seed)
    r = np.full(BEAMS, float(value))
    r[rng.random(BEAMS) < dropout] = 0.0
    r[list(BLOCKED)] = 0.0
    return r


def cluster(x, y=0.0):
    return dict(centre=np.array([x, y]), lo=np.array([x - 0.1, y - 0.1]),
                hi=np.array([x + 0.1, y + 0.1]), n=10)


def tracker(**over):
    cfg = dict(TRACK_CFG)
    cfg.update(over)
    t = ob.Tracker(cfg)
    return t


def confirmed(t, x, at=0.0):
    for i in range(int(TRACK_CFG['confirm_hits'])):
        t.step([cluster(x)], at + i * 0.1)
    tr = t.tracks[-1]
    tr.confirmed = True
    tr.static = True
    return tr


class RealLidarClearing(unittest.TestCase):
    def test_no_return_beams_no_longer_keep_a_ghost_forever(self):
        t = tracker()
        confirmed(t, 1.5)
        angles, ranges = real_angles(), real_ranges()
        removed = 0
        for i in range(4):
            now = 1.0 + 0.1 * i
            t.step([], now)
            removed += t.clear_visible_free((0., 0., 0.), angles, ranges, 0.01, 64.0, now)
        self.assertEqual(removed, 1)
        self.assertEqual(t.tracks, [])

    def test_a_nearer_return_in_the_cone_still_blocks_clearing(self):
        t = tracker()
        confirmed(t, 1.5)
        angles, ranges = real_angles(), real_ranges()
        ranges[int((0.0 - ANGLE_MIN) / ANGLE_STEP)] = 0.9
        for i in range(4):
            now = 1.0 + 0.1 * i
            t.step([], now)
            self.assertEqual(
                t.clear_visible_free((0., 0., 0.), angles, ranges, 0.01, 64.0, now), 0)
        self.assertEqual(len(t.tracks), 1)

    def test_a_blind_patch_across_the_cone_is_not_free(self):
        t = tracker()
        confirmed(t, 1.5)
        angles = real_angles()
        ranges = np.full(BEAMS, 4.0)
        bearing = int((0.0 - ANGLE_MIN) / ANGLE_STEP)
        ranges[bearing - 20:bearing + 21] = 0.0
        for i in range(4):
            now = 1.0 + 0.1 * i
            t.step([], now)
            self.assertEqual(
                t.clear_visible_free((0., 0., 0.), angles, ranges, 0.01, 64.0, now), 0)
        self.assertEqual(len(t.tracks), 1)

    def test_an_obstacle_still_in_view_is_never_cleared(self):
        t = tracker()
        confirmed(t, 1.5)
        angles = real_angles()
        ranges = real_ranges()
        bearing = int((0.0 - ANGLE_MIN) / ANGLE_STEP)
        ranges[bearing - 4:bearing + 5] = 1.4
        for i in range(6):
            now = 1.0 + 0.1 * i
            t.step([cluster(1.5)], now)
            self.assertEqual(
                t.clear_visible_free((0., 0., 0.), angles, ranges, 0.01, 64.0, now), 0)
        self.assertEqual(len(t.tracks), 1)


class GapRule(unittest.TestCase):
    def centre_beam(self):
        return int((0.0 - ANGLE_MIN) / ANGLE_STEP)

    def run_scans(self, ranges):
        t = tracker()
        confirmed(t, 1.5)
        angles = real_angles()
        removed = 0
        for i in range(4):
            now = 1.0 + 0.1 * i
            t.step([], now)
            removed += t.clear_visible_free((0., 0., 0.), angles, ranges, 0.01, 64.0, now)
        return removed

    def test_two_missing_beams_still_count_as_free(self):
        ranges = np.full(BEAMS, 4.0)
        b = self.centre_beam()
        ranges[b:b + 2] = 0.0
        self.assertEqual(self.run_scans(ranges), 1)

    def test_three_missing_beams_in_a_row_do_not(self):
        ranges = np.full(BEAMS, 4.0)
        b = self.centre_beam()
        ranges[b:b + 3] = 0.0
        self.assertEqual(self.run_scans(ranges), 0)


class RememberedCap(unittest.TestCase):
    def test_eight_unseen_static_tracks_collapse_to_the_cap(self):
        t = tracker()
        for i in range(8):
            confirmed(t, 2.0 + 0.8 * i, at=0.0)
        self.assertEqual(len(t.tracks), 8)
        t.step([], 5.0)
        self.assertEqual(len(t.tracks), int(TRACK_CFG['static_max_remembered']))
        self.assertEqual(t.dropped_remembered, 8 - int(TRACK_CFG['static_max_remembered']))

    def test_the_oldest_unseen_tracks_are_the_ones_dropped(self):
        t = tracker(static_max_remembered=2)
        old = [confirmed(t, 2.0 + i, at=0.0) for i in range(3)]
        fresh = confirmed(t, 9.0, at=4.5)
        t.step([], 5.0)
        kept = {id(tr) for tr in t.tracks}
        self.assertIn(id(fresh), kept)
        self.assertNotIn(id(old[0]), kept)
        self.assertEqual(len(t.tracks), 3)

    def test_tracks_seen_in_this_scan_are_never_dropped(self):
        t = tracker(static_max_remembered=1)
        kept = [confirmed(t, 2.0 + i, at=0.0) for i in range(4)]
        t.step([cluster(2.0 + i) for i in range(4)], 5.0)
        self.assertEqual(len(t.tracks), 4)
        self.assertEqual(t.dropped_remembered, 0)

    def test_the_cap_is_off_when_unset(self):
        t = tracker(static_max_remembered=0)
        for i in range(8):
            confirmed(t, 2.0 + 0.8 * i, at=0.0)
        t.step([], 5.0)
        self.assertEqual(len(t.tracks), 8)


class ShippedConfig(unittest.TestCase):
    def test_both_models_carry_the_same_new_limits(self):
        limo1 = yaml.safe_load((RACE.parent / 'config/default_LIMO1.yaml').read_text())
        for cfg in (CFG, limo1):
            track = cfg['race']['obs2']['track']
            self.assertEqual(track['static_max_remembered'], 4)
            self.assertEqual(track['free_gap_beams'], 2)
            self.assertEqual(track['dynamic_forget_s'], 0.8)
            self.assertEqual(track['tentative_forget_s'], 0.5)

    def test_the_exam_has_two_obstacles_so_the_cap_leaves_headroom(self):
        self.assertGreaterEqual(int(TRACK_CFG['static_max_remembered']), 2)


if __name__ == '__main__':
    unittest.main()
