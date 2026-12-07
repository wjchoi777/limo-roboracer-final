#!/usr/bin/env python3
"""The one line mapping prints about the track it just measured."""
import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
REPO = RACE.parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag'), str(RACE / 'sim_worlds')]
import racelib as rl
import gen_tight_track as gt
import mapping_real as mr

CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())


def ring(radius, n=900):
    t = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    return np.stack([radius * np.cos(t), radius * np.sin(t)], axis=1)


def write_map(tmp, center, width, wall=0.2, resolution=0.05):
    center = gt.align_to_origin(center)
    half = gt.half_widths(center, 0.5 * width, 0.5 * width, 41, wall, 0.05, 1.0, 0.25)
    free, _, origin, res = gt.rasterize_corridor(center, half, wall, resolution, 0.35)
    free = gt.keep_start_component(free, origin, res, (0.0, 0.0))
    rl.save_pgm(str(tmp / 'map.pgm'),
                np.where(free, 255, 0).astype(np.uint8)[::-1, :])
    (tmp / 'map.yaml').write_text(
        'image: map.pgm\nmode: trinary\nresolution: %.3f\norigin: [%.6f, %.6f, 0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
        % (res, origin[0], origin[1]))
    np.save(str(tmp / 'map_traj.npy'), rl.resample_closed(center, 400))
    return str(tmp / 'map'), str(tmp / 'map_traj.npy')


class TrackMeasurement(unittest.TestCase):
    def measure(self, width, center=None, verified=None):
        cfg = yaml.safe_load(yaml.safe_dump(CFG))
        if verified is not None:
            cfg['limits']['track_width_min_verified_m'] = verified
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'track'
            tmp.mkdir()
            stem, traj = write_map(tmp, ring(1.6) if center is None else center, width)
            return mr.track_geometry(stem, traj, cfg, True, lambda *a: None)

    def test_the_line_carries_width_curvature_and_the_adopted_cap(self):
        out = self.measure(1.5)
        self.assertAlmostEqual(out['corridor_width_min_m'], 1.5, delta=0.12)
        self.assertAlmostEqual(out['kappa_min_est'], 1.0 / 1.6, delta=0.25)
        self.assertAlmostEqual(out['kappa_cap'], 1.4)
        self.assertEqual(out['kappa_cap_source'], 'base')
        for piece in ('최소 통로 폭', '최소 곡률', '채택 곡률 상한'):
            self.assertIn(piece, out['line'])

    def test_a_corridor_under_the_verified_width_warns(self):
        out = self.measure(0.8, verified=1.38)
        self.assertLess(out['corridor_width_min_m'], 1.38)
        self.assertIn('WARNING', out['warning'])
        self.assertIn('검증된 안전 폭', out['warning'])

    def test_a_corridor_over_the_verified_width_does_not_warn(self):
        out = self.measure(1.5, verified=1.0)
        self.assertGreater(out['corridor_width_min_m'], 1.0)
        self.assertIsNone(out['warning'])

    def test_an_unset_verified_width_says_so_instead_of_passing_silently(self):
        out = self.measure(1.5, verified=0.0)
        self.assertIsNotNone(out['warning'])
        self.assertIn('track_width_min_verified_m', out['warning'])

    def test_a_tight_corner_reports_the_relaxed_cap(self):
        hull = rl.resample_closed(gt.centerline(0.6, 1.3, 3.2, 0.02), 800)
        out = self.measure(0.62, center=hull)
        self.assertGreater(out['kappa_min_est'], 1.4)
        self.assertAlmostEqual(out['kappa_cap'], 1.8)
        self.assertEqual(out['kappa_cap_source'], 'relaxed')

    def test_the_measurement_is_cheap_enough_for_the_mapping_banner(self):
        self.assertLess(self.measure(1.5)['seconds'], 5.0)

    def test_a_wide_gentle_loop_has_turning_room_and_no_tight_section(self):
        out = self.measure(1.5, verified=1.0)
        self.assertIsNone(out['fail'])
        self.assertIsNone(out['tight'])
        self.assertGreater(out['fit']['room_min_m'], 0.5)
        self.assertIn('선회 여유', out['line'])

    def test_a_narrow_tight_corner_is_named_as_narrow_and_curved(self):
        hull = rl.resample_closed(gt.centerline(0.6, 1.3, 3.2, 0.02), 800)
        out = self.measure(0.9, center=hull, verified=1.38)
        self.assertIsNotNone(out['tight'])
        self.assertLessEqual(out['tight']['width_m'], out['narrow_width_m'])
        self.assertGreaterEqual(out['tight']['kappa'], out['narrow_kappa'])
        self.assertTrue(any('좁고 급한 구간' in w for w in out['warnings']))

    def test_a_wide_corner_of_the_same_radius_is_not_flagged(self):
        hull = rl.resample_closed(gt.centerline(0.6, 1.3, 3.2, 0.02), 800)
        out = self.measure(1.5, center=hull, verified=1.0)
        self.assertIsNone(out['tight'])

    def test_a_corridor_the_body_cannot_turn_in_fails(self):
        hull = rl.resample_closed(gt.centerline(0.6, 1.3, 3.2, 0.02), 800)
        out = self.measure(0.45, center=hull, verified=1.38)
        self.assertIsNotNone(out['fail'])
        self.assertLess(out['fit']['room_min_m'], 0.0)
        self.assertIn('지나갈 수 없다', out['fail'])

    def test_the_real_body_needs_less_room_than_the_sim_body(self):
        hull = rl.resample_closed(gt.centerline(0.6, 1.3, 3.2, 0.02), 800)
        cfg = yaml.safe_load(yaml.safe_dump(CFG))
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'track'
            tmp.mkdir()
            stem, traj = write_map(tmp, hull, 0.9)
            a = mr.track_geometry(stem, traj, cfg, True, lambda *x: None)
            b = mr.track_geometry(stem, traj, cfg, False, lambda *x: None)
        self.assertGreater(b['fit']['room_min_m'], a['fit']['room_min_m'])
        self.assertAlmostEqual(b['body_m'][0], cfg['body']['length_m'])
        self.assertAlmostEqual(a['body_m'][0], cfg['body']['sim_length_m'])

    def test_swept_width_matches_the_body_on_a_straight(self):
        self.assertAlmostEqual(float(rl.swept_width([0.0], 0.37, 0.31)[0]), 0.31, delta=0.01)
        self.assertGreater(float(rl.swept_width([1.5], 0.37, 0.31)[0]), 0.31)

    def test_both_configs_carry_the_verified_width(self):
        for name in ('robot.yaml', 'default_LIMO1.yaml'):
            cfg = yaml.safe_load((RACE.parent / 'config' / name).read_text())
            self.assertGreater(cfg['limits']['track_width_min_verified_m'], 0.0)
            self.assertGreater(cfg['limits']['track_width_narrow_m'], 0.0)
            self.assertGreater(cfg['limits']['track_kappa_narrow'], 0.0)


if __name__ == '__main__':
    unittest.main()
