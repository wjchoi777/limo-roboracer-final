#!/usr/bin/env python3
"""curvature cap pre-check: windowed curvature, corridor widening, cap choice, reports."""
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
REPO = RACE.parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag'), str(RACE / 'sim_worlds')]
import racelib as rl
import gen_tight_track as gt

PY = sys.executable or '/usr/bin/python3'
MARGIN = 0.205


def circle(radius, n=400):
    t = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    return np.stack([radius * np.cos(t), radius * np.sin(t)], axis=1)


def hull_track(tight, wide, dist, step=0.02):
    return gt.centerline(tight, wide, dist, step)


def build_map(tmp, center, tight_width, wide_width=None, wall=0.2, resolution=0.05):
    center = gt.align_to_origin(center)
    half = gt.half_widths(center, 0.5 * tight_width,
                          0.5 * (wide_width or tight_width), 41, wall, 0.05, 1.0, 0.25)
    free, _, origin, res = gt.rasterize_corridor(center, half, wall, resolution, 0.35)
    free = gt.keep_start_component(free, origin, res, (0.0, 0.0))
    rl.save_pgm(str(tmp / 'map.pgm'),
                np.where(free, 255, 0).astype(np.uint8)[::-1, :])
    (tmp / 'map.yaml').write_text(
        'image: map.pgm\nmode: trinary\nresolution: %.3f\norigin: [%.6f, %.6f, 0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
        % (res, origin[0], origin[1]))
    traj = rl.resample_closed(center, 240)
    np.save(str(tmp / 'map_traj.npy'), traj)
    with open(str(tmp / 'start_pose.yaml'), 'w') as fh:
        yaml.safe_dump({'map_name': tmp.name, 'frame': 'map',
                        'mapping_start': {'map': [0.0, 0.0, 0.0],
                                          'odom': [0.0, 1.0, 0.0]},
                        'race_initial': [0.0, 0.0, 0.0], 'odom_topic': '/odom'},
                       fh, sort_keys=False)
    free, occ, res, origin, _ = rl.load_map(str(tmp / 'map.yaml'))
    drivable = rl.drivable_mask(free, occ, res, origin, (traj[0, 0], traj[0, 1]),
                                log=lambda *a: None)
    field = rl.WallField(drivable, res, origin, max_dist=4.0)
    seed = rl.traj_seed(str(tmp / 'map_traj.npy'), field, log=lambda *a: None)
    return field, drivable, seed


class WindowedCurvature(unittest.TestCase):
    def test_circle_radius_is_recovered(self):
        for radius in (0.55, 0.8, 2.0):
            k = rl.curvature_windowed(circle(radius), 0.18)
            self.assertAlmostEqual(float(np.abs(k).max()), 1.0 / radius, delta=0.01 / radius)

    def test_resampling_jitter_does_not_inflate_the_peak(self):
        pts = rl.resample_closed(circle(0.6, 197), 800)
        plain = float(np.abs(rl.path_curvature(pts)[0]).max())
        windowed = float(np.abs(rl.curvature_windowed(pts, 0.18)).max())
        self.assertGreater(plain, 1.0 / 0.6 * 1.05)
        self.assertLess(windowed, 1.0 / 0.6 * 1.02)

    def test_window_never_collapses_to_one_step(self):
        pts = circle(0.6, 24)
        k = rl.curvature_windowed(pts, 0.001)
        self.assertAlmostEqual(float(np.abs(k).max()), 1.0 / 0.6, delta=0.1)


class Widening(unittest.TestCase):
    def test_uniform_room_reaches_the_offset_radius(self):
        center = rl.resample_closed(hull_track(0.55, 0.95, 3.5), 400)
        _, nrm = rl.compute_normals(center)
        for room in (0.085, 0.12, 0.3):
            lo = np.full(len(center), -room)
            hi = np.full(len(center), room)
            _, k, _ = rl.min_curvature_line(center, nrm, lo, hi)
            self.assertAlmostEqual(k, 1.0 / (0.55 + room), delta=0.05)

    def test_no_room_keeps_the_centre_line(self):
        center = rl.resample_closed(hull_track(0.55, 0.95, 3.5), 400)
        _, nrm = rl.compute_normals(center)
        zero = np.zeros(len(center))
        line, k, at = rl.min_curvature_line(center, nrm, zero, zero)
        self.assertAlmostEqual(k, float(np.abs(rl.curvature_windowed(center, 0.18)).max()))
        self.assertEqual(at[0], 'none')
        self.assertTrue(np.allclose(line, center))

    def test_widening_never_leaves_the_bounds(self):
        center = rl.resample_closed(hull_track(0.6, 1.3, 3.2), 400)
        k = rl.curvature_windowed(center, 0.18)
        lo = np.full(len(center), -0.1)
        hi = np.full(len(center), 0.07)
        for win in (0, 9, 41):
            for alpha in (0.3, 1.0):
                d = rl.widen_offsets(k, lo, hi, win, alpha)
                self.assertGreaterEqual(float(d.min()), -0.1 - 1e-12)
                self.assertLessEqual(float(d.max()), 0.07 + 1e-12)


class CapChoice(unittest.TestCase):
    def test_estimate_at_or_under_the_base_keeps_the_base(self):
        for est in (0.5, 1.0, 1.4):
            self.assertEqual(rl.pick_kappa_cap(est, 1.4, 1.8), (1.4, 'base'))

    def test_estimate_over_the_base_takes_the_relaxed_cap(self):
        for est in (1.4001, 1.5, 3.0):
            self.assertEqual(rl.pick_kappa_cap(est, 1.4, 1.8), (1.8, 'relaxed'))

    def test_a_relaxed_cap_that_is_not_higher_is_ignored(self):
        self.assertEqual(rl.pick_kappa_cap(2.0, 1.4, 1.4), (1.4, 'base'))
        self.assertEqual(rl.pick_kappa_cap(2.0, 1.4, 1.0), (1.4, 'base'))


class GateUsesPerPointCurvature(unittest.TestCase):
    def test_score_candidate_reports_the_per_point_peak(self):
        pts = rl.resample_closed(circle(0.6, 197), 800)
        kappa, ds, heading = rl.path_curvature(pts)
        field = rl.WallField(np.ones((200, 200), dtype=bool), 0.05, (-5.0, -5.0),
                             max_dist=1.0)
        sc = rl.score_candidate(field, pts, heading, kappa, ds,
                                np.ones(len(pts)), 1.4, None, None, 0.37, 0.31)
        windowed = float(np.abs(rl.curvature_windowed(pts, 0.18)).max())
        self.assertAlmostEqual(sc['maxk'], float(np.abs(kappa).max()))
        self.assertGreater(sc['maxk'], windowed)

    def test_a_cap_between_the_two_readings_still_rejects(self):
        pts = rl.resample_closed(circle(0.6, 197), 800)
        kappa, _, _ = rl.path_curvature(pts)
        per_point = float(np.abs(kappa).max())
        windowed = float(np.abs(rl.curvature_windowed(pts, 0.18)).max())
        self.assertGreater(per_point, windowed)
        cap = 0.5 * (per_point + windowed)
        sc = {'maxk': per_point, 'minclr': 0.5, 'pathclr': 0.5, 'length': 3.8,
              'n_lt08': 0}
        limits = {'path_kappa_cap': cap, 'kappa_steer_cap': 2.054,
                  'kappa_command_cap': 2.0}
        fails = rl.candidate_fails(sc, limits)
        self.assertTrue(any('over the path limit' in f for f in fails))
        self.assertEqual(rl.candidate_fails(dict(sc, maxk=windowed), limits), [])

    def test_the_command_limit_rejects_what_the_steering_line_allows(self):
        sc = {'maxk': 2.03, 'minclr': 0.5, 'pathclr': 0.5, 'length': 7.5, 'n_lt08': 0}
        limits = {'path_kappa_cap': 2.5, 'kappa_steer_cap': 2.054,
                  'kappa_command_cap': 2.0}
        fails = rl.candidate_fails(sc, limits)
        self.assertEqual(len(fails), 1)
        self.assertIn('over the command limit 2.0000', fails[0])
        self.assertIn('per-point', fails[0])

    def test_under_the_command_limit_passes(self):
        sc = {'maxk': 1.99, 'minclr': 0.5, 'pathclr': 0.5, 'length': 7.5, 'n_lt08': 0}
        self.assertEqual(rl.candidate_fails(sc, {'path_kappa_cap': 2.5,
                                                 'kappa_steer_cap': 2.054,
                                                 'kappa_command_cap': 2.0}), [])

    def test_a_missing_command_cap_changes_nothing(self):
        sc = {'maxk': 2.03, 'minclr': 0.5, 'pathclr': 0.5, 'length': 7.5, 'n_lt08': 0}
        self.assertEqual(rl.candidate_fails(sc, {'path_kappa_cap': 2.5,
                                                 'kappa_steer_cap': 2.054}), [])


class FloorEstimate(unittest.TestCase):
    def test_a_tight_narrow_corner_needs_more_than_the_base_cap(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'tight'
            tmp.mkdir()
            center = rl.resample_closed(hull_track(0.6, 1.3, 3.2), 800)
            field, free, seed = build_map(tmp, center, 0.62, 1.1)
            started = time.time()
            est = rl.kappa_floor_estimate(seed, field, free, MARGIN)
            self.assertGreater(est['kappa_min_est'], 1.4)
            self.assertLess(est['kappa_min_est'], est['kappa_seed_center'])
            self.assertLess(est['seconds'], 5.0)
            self.assertLess(time.time() - started, 15.0)

    def test_a_wide_gentle_loop_stays_under_the_base_cap(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'wide'
            tmp.mkdir()
            center = rl.resample_closed(circle(1.6, 900), 900)
            field, free, seed = build_map(tmp, center, 1.1)
            est = rl.kappa_floor_estimate(seed, field, free, MARGIN)
            self.assertLess(est['kappa_min_est'], 1.4)
            self.assertLess(est['seconds'], 5.0)

    def test_the_point_count_follows_the_lap_length(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'wide'
            tmp.mkdir()
            center = rl.resample_closed(circle(1.6, 900), 900)
            field, free, seed = build_map(tmp, center, 1.1)
            coarse = rl.kappa_floor_estimate(seed, field, free, MARGIN, step_m=0.1)
            fine = rl.kappa_floor_estimate(seed, field, free, MARGIN, step_m=0.02)
            self.assertLess(coarse['points'], fine['points'])
            self.assertAlmostEqual(coarse['kappa_min_est'], fine['kappa_min_est'], delta=0.3)


class Config(unittest.TestCase):
    def test_both_configs_carry_the_relaxed_cap_and_the_pre_check_keys(self):
        for name in ('robot.yaml', 'default_LIMO1.yaml'):
            cfg = yaml.safe_load((RACE.parent / 'config' / name).read_text())
            self.assertEqual(cfg['limits']['path_kappa_max'], 1.4)
            self.assertEqual(cfg['limits']['path_kappa_max_relaxed'], 1.8)
            path = cfg['race']['path']
            self.assertEqual(path['kappa_cap'], 0.0)
            self.assertEqual(path['precheck_enable'], 1)
            self.assertEqual(path['widen_when_over_cap'], 1)
            self.assertGreater(path['precheck_step_m'], 0.0)
            self.assertGreater(path['precheck_window_m'], 0.0)
            self.assertLess(cfg['limits']['path_kappa_max_relaxed'],
                            cfg['race']['control']['kappa_max'])
            self.assertLess(cfg['limits']['path_kappa_max_relaxed'],
                            cfg['vehicle']['kappa_max_theoretical']
                            * path['kappa_safety_frac'])


class Precompute(unittest.TestCase):
    def build(self, tmp, center, tight_width, wide_width=None, **cfg_edit):
        build_map(tmp, center, tight_width, wide_width)
        cfg = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
        for dotted, value in cfg_edit.items():
            node = cfg
            keys = dotted.split('__')
            for k in keys[:-1]:
                node = node[k]
            node[keys[-1]] = value
        cfg_path = tmp / 'cfg.yaml'
        with open(str(cfg_path), 'w') as fh:
            yaml.safe_dump(cfg, fh, sort_keys=False)
        out = subprocess.run(
            [PY, str(RACE / 'precompute_real.py'), '--sim', '--yes', '--fast',
             '--config', str(cfg_path), '--map-name', tmp.name,
             '--map-yaml', str(tmp / 'map.yaml'), '--traj', str(tmp / 'map_traj.npy'),
             '--out', str(tmp / 'global_path.npz'), '--logdir', str(tmp / 'log')],
            cwd=str(REPO), capture_output=True, text=True, timeout=900)
        report = json.loads((tmp / 'log' / 'precompute_real.json').read_text())
        return out, report, (tmp / 'log' / 'precompute_real.md').read_text()

    def test_a_tight_corner_adopts_the_relaxed_cap_and_reports_the_pre_check(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'tight'
            tmp.mkdir()
            center = rl.resample_closed(hull_track(0.6, 1.3, 3.2), 800)
            out, report, md = self.build(tmp, center, 0.62, 1.1)
            self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
            self.assertAlmostEqual(report['kappa_cap'], 1.8)
            self.assertEqual(report['kappa_cap_source'], 'pre-check relaxed')
            self.assertAlmostEqual(report['kappa_cap_base'], 1.4)
            pk = report['kappa_precheck']
            self.assertGreater(pk['kappa_min_est'], 1.4)
            self.assertGreater(pk['seconds'], 0.0)
            self.assertLess(pk['seconds'], 5.0)
            self.assertIn('curvature cap pre-check', md)
            self.assertIn('pre-check relaxed', md)
            self.assertLessEqual(report['max_kappa'], 1.8 + 1e-9)

    def test_a_wide_loop_keeps_the_base_cap(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'wide'
            tmp.mkdir()
            center = rl.resample_closed(circle(1.6, 900), 900)
            out, report, md = self.build(tmp, center, 1.1)
            self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
            self.assertAlmostEqual(report['kappa_cap'], 1.4)
            self.assertEqual(report['kappa_cap_source'], 'pre-check base')
            self.assertLess(report['kappa_precheck']['kappa_min_est'], 1.4)
            self.assertIn('curvature cap pre-check', md)

    def test_the_relaxed_cap_cannot_pass_the_steering_and_command_limits(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'tight'
            tmp.mkdir()
            center = rl.resample_closed(hull_track(0.6, 1.3, 3.2), 800)
            out, report, _ = self.build(tmp, center, 0.62, 1.1,
                                        limits__path_kappa_max_relaxed=9.0)
            self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
            cfg = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
            self.assertAlmostEqual(report['kappa_cap'],
                                   float(cfg['race']['control']['kappa_max']))
            self.assertLessEqual(report['kappa_cap'],
                                 report['limits']['kappa_steer_cap'] + 1e-9)

    def test_a_forced_cap_over_the_command_limit_cannot_pass(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'tight'
            tmp.mkdir()
            center = rl.resample_closed(hull_track(0.6, 1.3, 3.2), 800)
            out, report, md = self.build(tmp, center, 0.62, 1.1,
                                         race__path__kappa_cap=2.5)
            self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
            cfg = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
            command = float(cfg['race']['control']['kappa_max'])
            self.assertAlmostEqual(report['kappa_command_cap'], command)
            self.assertAlmostEqual(report['limits']['kappa_command_cap'], command)
            if report['max_kappa'] > command:
                self.assertNotEqual(report['verdict'], 'PASS')
                self.assertTrue(any('command limit' in w for w in report['warnings']))
            for cand in report['candidates']:
                if cand['score']['maxk'] > command:
                    self.assertTrue(any('command limit' in f for f in cand['fails']))

    def test_the_report_carries_both_curvature_readings(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'tight'
            tmp.mkdir()
            center = rl.resample_closed(hull_track(0.6, 1.3, 3.2), 800)
            out, report, md = self.build(tmp, center, 0.62, 1.1)
            self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
            self.assertIn('max_kappa_windowed', report)
            self.assertGreater(report['max_kappa_windowed'], 0.0)
            self.assertAlmostEqual(report['max_kappa'], report['score']['maxk'])
            self.assertIn('per-point max |kappa|', md)
            self.assertIn('windowed max |kappa|', md)
            self.assertIn('per-point command limit', md)

    def test_an_explicit_kappa_cap_skips_the_pre_check(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'tight'
            tmp.mkdir()
            center = rl.resample_closed(hull_track(0.6, 1.3, 3.2), 800)
            out, report, _ = self.build(tmp, center, 0.62, 1.1,
                                        race__path__kappa_cap=1.4)
            self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
            self.assertAlmostEqual(report['kappa_cap'], 1.4)
            self.assertEqual(report['kappa_cap_source'], 'config kappa_cap')
            self.assertIsNone(report['kappa_precheck'])

    def test_the_pre_check_can_be_switched_off(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'tight'
            tmp.mkdir()
            center = rl.resample_closed(hull_track(0.6, 1.3, 3.2), 800)
            out, report, _ = self.build(tmp, center, 0.62, 1.1,
                                        race__path__precheck_enable=0)
            self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
            self.assertAlmostEqual(report['kappa_cap'], 1.4)
            self.assertEqual(report['kappa_cap_source'], 'base')
            self.assertIsNone(report['kappa_precheck'])
            self.assertEqual(report['verdict'], 'WARN')
            self.assertNotIn('taking the relaxed cap', out.stdout)
            self.assertNotIn('retrying with corridor widening', out.stdout)

    def test_a_corner_the_optimiser_cuts_falls_back_to_the_relaxed_cap(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'cut'
            tmp.mkdir()
            center = rl.resample_closed(hull_track(0.75, 1.3, 8.0), 1100)
            out, report, md = self.build(tmp, center, 1.0)
            self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
            self.assertLess(report['kappa_precheck']['kappa_min_est'], 1.4)
            self.assertIn('taking the relaxed cap', out.stdout)
            self.assertEqual(report['kappa_cap_source'], 'fallback relaxed')
            self.assertEqual(report['verdict'], 'PASS')
            self.assertGreater(report['max_kappa'], 1.4)
            self.assertLessEqual(report['max_kappa'], 1.8 + 1e-9)
            self.assertGreaterEqual(report['score']['minclr'], 0.07)
            self.assertFalse(report['corridor_widening'])

    def test_without_a_higher_cap_the_same_corner_only_warns(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'cut'
            tmp.mkdir()
            center = rl.resample_closed(hull_track(0.75, 1.3, 8.0), 1100)
            out, report, _ = self.build(tmp, center, 1.0,
                                        limits__path_kappa_max_relaxed=1.4,
                                        race__path__widen_when_over_cap=0)
            self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
            self.assertEqual(report['verdict'], 'WARN')
            self.assertGreater(report['max_kappa'], 1.4)
            self.assertNotIn('taking the relaxed cap', out.stdout)
            self.assertNotIn('retrying with corridor widening', out.stdout)

    def test_one_optimisation_pass_only(self):
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d) / 'tight'
            tmp.mkdir()
            center = rl.resample_closed(hull_track(0.6, 1.3, 3.2), 800)
            out, report, _ = self.build(tmp, center, 0.62, 1.1)
            self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
            self.assertEqual(list(report['timings_s']), ['main'])
            self.assertEqual(len(report['candidates']), 1)
            self.assertEqual(out.stdout.count('curvature cap 1.800 1/m from'), 1)
            self.assertLess(report['kappa_precheck']['seconds'],
                            report['timings_s']['main'])


if __name__ == '__main__':
    unittest.main()
