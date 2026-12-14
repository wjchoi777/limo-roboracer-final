#!/usr/bin/env python3
"""planner-v1: Frenet sampling planner contract, no-solution handling, budget, dynamic gates."""
import json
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
import frenet_planner as fp
import obstacles as ob
import racelib as rl
import race_node_real as rn
from test_safety import FakePub, circle_path, make_checker

S = types.SimpleNamespace
BODY = {'length': 0.37, 'width': 0.31}


def frenet_cfg(**kw):
    cfg = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
    fc = dict(cfg['race']['obs2']['frenet'])
    fc.update(kappa_max=2.0, a_lat_max=1.4, a_long_max=0.6)
    fc.update(kw)
    return cfg, fc


def load_fixture(name):
    with np.load(RACE / 'tests' / 'fixtures' / name, allow_pickle=True) as d:
        data = {k: d[k] for k in d.files}
    cfg = json.loads(str(data['cfg']))
    path = {k: data[k] for k in ('path_xy', 'path_normals', 'path_heading', 'path_ds',
                                 'path_kappa', 'left_b', 'right_b')}
    field = rl.WallField(data['field_free'], float(data['resolution']), data['origin'])
    return data, cfg, path, field


def make_fixture_planners(data, cfg, path, field):
    plan_cfg = dict(cfg['race']['obs2']['plan'])
    fc = dict(cfg['race']['obs2'].get('frenet', {}))
    fc.update(kappa_max=2.0, a_lat_max=1.4, a_long_max=0.6)
    ctl = dict(cfg['race']['control'])
    ctl['lookahead_min'] = ctl['lookahead_min_m']
    ctl['avoid_control'] = cfg['race']['obs2']['avoid_control']
    checker = ob.TrajectoryChecker(path, field, ctl, BODY, cfg['race']['obs2']['rollout'])
    frenet = fp.FrenetPlanner(field, path, fc, BODY, plan_cfg=plan_cfg)
    frenet.attach_checker(checker)
    return frenet, checker


def run_fixture(planner, data, **kw):
    return planner.plan(int(data['start_idx']), int(data['n_ahead']), 5, data['plan_obs'],
                        data['prev_offset'], float(data['speed_max']), pose=data['pose'],
                        v=float(data['v']), kappa0=float(data['kappa0']),
                        static_obs=data['obs'], **kw)


def circle_planner(**kw):
    path = circle_path()
    checker = make_checker(path)
    _, fc = frenet_cfg(**kw)
    planner = fp.FrenetPlanner(checker.field, path, fc, BODY)
    planner.attach_checker(checker)
    return path, planner, checker


def pose_at(path, idx, lat=0.0, heading_err=0.0):
    x = path['path_xy'][idx] + path['path_normals'][idx] * lat
    return (float(x[0]), float(x[1]), float(path['path_heading'][idx] + heading_err))


def box_at(path, idx, lat, size=0.4):
    c = path['path_xy'][idx] + path['path_normals'][idx] * lat
    return ob.box_outline(c[0], c[1], size, size, yaw=float(path['path_heading'][idx]), n=6)


def plan_clearance(planner, idxs, off, obs):
    worst = float('inf')
    for i, o in zip(idxs, off):
        c = planner.path_xy[i] + planner.normals[i] * o
        worst = min(worst, ob.solid_body_obstacle_distance((c[0], c[1], planner.heading[i]),
                                                           BODY['length'], BODY['width'], obs))
    return worst


class ChicaneFixture(unittest.TestCase):
    def setUp(self):
        self.data, self.cfg, self.path, self.field = load_fixture('chicane_seed010.npz')
        self.frenet, self.checker = make_fixture_planners(
            self.data, self.cfg, self.path, self.field)

    def test_frenet_threads_both_obstacles_at_nominal_margins(self):
        idxs, off, cap, info = run_fixture(self.frenet, self.data)
        self.assertEqual(len(info), 2)
        self.assertTrue(all(i['feasible'] for i in info))
        self.assertEqual(max(i['relax_stage'] for i in info), 0)
        self.assertGreater(info[0]['offset'], -0.05)
        self.assertLess(info[1]['offset'], -0.4)
        self.assertGreaterEqual(plan_clearance(self.frenet, idxs, off, self.data['obs']), 0.2)
        xy = self.frenet._offset_xy(idxs, off)
        kap = self.frenet._curvature(xy, self.frenet._headings(xy, idxs))
        self.assertLessEqual(float(np.abs(kap[1:]).max()), 2.0 * 0.92 + 1e-6)
        self.assertGreater(cap[5], 0.3)
        self.assertLessEqual(float(cap.max()), float(self.data['speed_max']) + 1e-9)
        self.assertAlmostEqual(float(off[-1]), 0.0, places=3)
        self.assertTrue(all(i['rollout'] for i in info))

    def test_budget_on_the_fixture(self):
        times = []
        for _ in range(5):
            t0 = time.perf_counter()
            run_fixture(self.frenet, self.data)
            times.append(1000.0 * (time.perf_counter() - t0))
        self.assertLess(sorted(times)[len(times) // 2], 50.0, times)

    def test_phantom_velocity_on_a_static_box_is_treated_as_static(self):
        tracks = json.loads(str(self.data['tracks']))
        t = tracks[0]
        ghost = [(t['x'], t['y'], 0.15, 0.05, 0.25)]
        _, off_a, _, info_a = run_fixture(self.frenet, self.data)
        _, off_b, _, info_b = run_fixture(self.frenet, self.data, dynamic_obstacles=ghost)
        self.assertTrue(all(i['feasible'] for i in info_b))
        np.testing.assert_allclose(off_a, off_b)
        self.assertGreaterEqual(self.frenet.relax_stats.get('dynamic_treated_static', 0), 1)


class CleanTrack(unittest.TestCase):
    def test_live_wall_only_forms_a_gate_when_the_route_loses_clearance(self):
        path, planner, _ = circle_planner()
        wall_indices = np.arange(125, 141)
        wall = path['path_xy'][wall_indices] + 0.7 * path['path_normals'][wall_indices]
        start = pose_at(path, 100)
        empty = np.empty((0, 2))
        prev = np.zeros(planner.n)
        _, off, cap, info = planner.plan(100, 90, 5, empty, prev, 0.8,
                                       pose=start, v=0.6, wall_obs=wall)
        self.assertEqual(info, [])
        self.assertTrue(np.all(cap == 0.8))
        self.assertFalse(np.any(off))
        wall = path['path_xy'][wall_indices] + 0.22 * path['path_normals'][wall_indices]
        _, off, cap, info = planner.plan(100, 90, 5, empty, prev, 0.8,
                                       pose=start, v=0.6, wall_obs=wall)
        self.assertTrue(info)
        self.assertTrue(np.any(np.abs(off) > 0.02) or cap[5] == 0.0)

    def test_no_obstacles_costs_nothing_and_returns_the_global_path(self):
        path, planner, _ = circle_planner()
        prev = np.zeros(800)
        pose = pose_at(path, 100, lat=0.12, heading_err=0.1)
        times = []
        for _ in range(20):
            t0 = time.perf_counter()
            idxs, off, cap, info = planner.plan(100, 90, 5, np.zeros((0, 2)), prev, 0.8,
                                                pose=pose, v=0.8)
            times.append(1000.0 * (time.perf_counter() - t0))
        self.assertEqual(len(idxs), 95)
        self.assertEqual(float(np.abs(off).max()), 0.0)
        self.assertTrue(np.all(cap == 0.8))
        self.assertEqual(info, [])
        self.assertLess(sorted(times)[10], 2.0, times)

    def test_leaving_an_avoidance_returns_to_zero_then_hands_back(self):
        path, planner, _ = circle_planner()
        prev = np.zeros(800)
        prev[95:130] = 0.4
        pose = pose_at(path, 100, lat=0.4)
        idxs, off, cap, info = planner.plan(100, 90, 5, np.zeros((0, 2)), prev, 0.8,
                                            pose=pose, v=0.5)
        self.assertAlmostEqual(float(off[5]), 0.4, places=2)
        self.assertAlmostEqual(float(off[-1]), 0.0, places=3)
        self.assertTrue(np.all(np.diff(off[5:]) <= 1e-9))
        pose = pose_at(path, 140, lat=0.02)
        idxs, off, cap, info = planner.plan(140, 90, 5, np.zeros((0, 2)), np.zeros(800), 0.8,
                                            pose=pose, v=0.5)
        self.assertEqual(float(np.abs(off).max()), 0.0)

    def test_small_return_keeps_the_offset_through_the_lookahead(self):
        path, planner, _ = circle_planner()
        start = 100
        s = np.arange(90) * planner.mean_ds
        end = round(1.2 / planner.mean_ds)
        prev = np.zeros(planner.n)
        prev[start - 5:start] = 0.045
        prev[start:start + len(s)] = planner._segment(s, 0, end, 0.045, 0.0, 0.0, len(s) - 1, 1.0)
        pose = pose_at(path, start, lat=0.045)
        _, off, cap, _ = planner.plan(start, len(s), 5, np.empty((0, 2)), prev, 1.0,
                                      pose=pose, v=0.3)
        lookahead = 5 + math.ceil(0.258 / planner.mean_ds)
        self.assertAlmostEqual(float(off[5]), 0.045)
        self.assertGreater(float(off[lookahead]), 0.03)
        self.assertAlmostEqual(float(off[-1]), 0.0)
        self.assertGreater(float(cap[5]), 0.0)


class SmoothRejoin(unittest.TestCase):
    def setUp(self):
        self.path, self.planner, _ = circle_planner()
        self.cfg = frenet_cfg()[0]['race']['obs2']['rejoin']
        self.start = 100
        self.pose = pose_at(self.path, self.start, lat=-0.956)
        self.prev = np.zeros(self.planner.n)

    def recover(self, obs, cfg=None):
        return self.planner.smooth_rejoin(self.start, 90, 5, obs, self.prev, self.pose, 0.0,
                                          1.0, self.cfg if cfg is None else cfg, False)

    def test_short_rejoin_stops_and_longer_rejoin_matches_the_global_tangent(self):
        short = dict(self.cfg, search_ahead_m=1.2)
        _, _, cap, info = self.recover(np.empty((0, 2)), short)
        self.assertEqual(float(cap.max()), 0.0)
        self.assertFalse(info[0]['feasible'])
        idxs, off, cap, info = self.recover(np.empty((0, 2)))
        self.assertTrue(info[0]['rollout'])
        self.assertAlmostEqual(off[5], -0.956)
        self.assertLessEqual(float(cap.max()), self.cfg['speed_mps'])
        merge = int(np.flatnonzero(idxs == info[0]['idx_b'])[0])
        self.assertGreater((merge - 5) * self.planner.mean_ds, 1.2)
        xy = self.planner._offset_xy(idxs[4:], off[4:])
        headings = self.planner._headings(xy, idxs[4:])
        curvature = self.planner._curvature(xy, headings)
        self.assertLessEqual(float(np.abs(curvature).max()), self.planner.kappa_phys)
        self.assertAlmostEqual(float(off[merge]), 0.0)
        self.assertLess(abs(headings[merge - 4] - self.planner.heading[idxs[merge]]), 0.02)

    def test_island_edge_delays_the_merge_and_blocked_route_keeps_zero_speed(self):
        _, _, _, clear = self.recover(np.empty((0, 2)))
        edge = box_at(self.path, 118, -0.15, size=0.16)
        _, _, cap, around = self.recover(edge)
        self.assertGreater(around[0]['idx_b'], clear[0]['idx_b'])
        self.assertGreaterEqual(around[0]['obs_clear'], self.cfg['obstacle_clear_m'])
        self.assertGreater(float(cap[5]), 0.0)
        across = np.vstack([edge, np.asarray(self.pose[:2])])
        _, _, cap, blocked = self.recover(across)
        self.assertEqual(float(cap.max()), 0.0)
        self.assertFalse(blocked[0]['feasible'])

    def test_following_an_accepted_rejoin_keeps_the_same_merge(self):
        idxs, off, _, info = self.recover(np.empty((0, 2)))
        self.prev[idxs] = off
        xy = self.planner._offset_xy(idxs, off)
        headings = self.planner._headings(xy, idxs)
        step = 13
        pose = (*xy[step], headings[step])
        _, _, _, continued = self.planner.smooth_rejoin(int(idxs[step]), 90, 5, np.empty((0, 2)),
                                                        self.prev, pose, 0.0, 1.0, self.cfg, True)
        self.assertTrue(continued[0]['rollout'])
        self.assertEqual(continued[0]['idx_b'], info[0]['idx_b'])


class NoSolution(unittest.TestCase):
    def wall_scene(self, gap_m):
        path, planner, _ = circle_planner()
        idx = 130
        pts = []
        lat = -1.2
        while lat <= 1.2:
            if abs(lat) > gap_m / 2.0 + 0.001:
                pts.append(box_at(path, idx, lat, size=0.12))
            lat += 0.12
        return path, planner, np.vstack(pts)

    def test_a_blocked_corridor_holds_with_cap_zero_and_an_explicit_reason(self):
        path, planner, obs = self.wall_scene(0.0)
        pose = pose_at(path, 100)
        idxs, off, cap, info = planner.plan(100, 90, 5, obs, np.zeros(800), 0.8, pose=pose, v=0.5)
        self.assertEqual(float(cap.max()), 0.0)
        self.assertEqual(len(info), 1)
        self.assertFalse(info[0]['feasible'])
        self.assertEqual(info[0]['side'], 'hold')
        self.assertIn('no_candidate', info[0]['reason'])
        self.assertIsNotNone(planner.blocked_since)
        planner.blocked_since -= 10.0
        idxs, off, cap, info = planner.plan(100, 90, 5, obs, np.zeros(800), 0.8, pose=pose, v=0.5)
        self.assertEqual(float(cap.max()), 0.0)
        self.assertGreaterEqual(planner.relax_stats.get('tried_creep', 0), 1)

    def test_a_hold_keeps_the_line_the_car_was_following(self):
        path, planner, obs = self.wall_scene(0.0)
        pose = pose_at(path, 100, lat=-0.3)
        prev = np.zeros(800)
        prev[90:200] = -0.3
        idxs, off, cap, info = planner.plan(100, 90, 5, obs, prev, 0.8, pose=pose, v=0.5)
        self.assertEqual(float(cap.max()), 0.0)
        self.assertFalse(info[0]['feasible'])
        self.assertTrue(np.allclose(off, prev[idxs]))
        self.assertEqual(planner.relax_stats.get('hold_keeps_previous_line', 0), 1)
        idxs, off, cap, info = planner.plan(100, 90, 5, obs, np.zeros(800), 0.8, pose=pose_at(path, 100), v=0.5)
        self.assertEqual(float(np.abs(off).max()), 0.0)

    def test_a_gap_too_narrow_for_the_margins_is_taken_at_creep_after_the_hold_budget(self):
        path, planner, obs = self.wall_scene(0.31 + 2 * 0.04)
        pose = pose_at(path, 100)
        idxs, off, cap, info = planner.plan(100, 90, 5, obs, np.zeros(800), 0.8, pose=pose, v=0.5)
        self.assertEqual(float(cap.max()), 0.0)
        planner.blocked_since -= planner.restart_after + 0.1
        idxs, off, cap, info = planner.plan(100, 90, 5, obs, np.zeros(800), 0.8, pose=pose, v=0.5)
        self.assertTrue(all(i['feasible'] for i in info))
        self.assertEqual(max(i['relax_stage'] for i in info), 3)
        self.assertGreater(cap[5], 0.0)
        k_gate = list(idxs).index(130)
        self.assertLessEqual(float(cap[k_gate - 4:k_gate + 5].max()), planner.creep + 1e-9)
        self.assertLessEqual(float(cap[5]), math.sqrt(planner.creep ** 2 + 2 * 0.6 * 0.063 * (k_gate - 9)) + 1e-6)
        self.assertGreater(plan_clearance(planner, idxs, off, obs), 0.0)
        # A creep plan keeps the timer: clearing it dropped stage 3 on the next
        # tick and the car alternated creep and hold instead of driving through.
        self.assertIsNotNone(planner.blocked_since)
        idxs, off, cap, info = planner.plan(100, 90, 5, obs, np.zeros(800), 0.8,
                                            pose=pose, v=0.5)
        self.assertGreater(float(cap.max()), 0.0)
        self.assertEqual(max(i['relax_stage'] for i in info), 3)

    def test_nonfinite_inputs_hold(self):
        path, planner, _ = circle_planner()
        pose = pose_at(path, 100)
        bad = np.array([[np.nan, 1.0]])
        idxs, off, cap, info = planner.plan(100, 90, 5, bad, np.zeros(800), 0.8, pose=pose, v=0.5)
        self.assertEqual(float(cap.max()), 0.0)
        self.assertEqual(info[0]['reason'], 'nonfinite_input')
        obs = box_at(path, 130, 0.0)
        idxs, off, cap, info = planner.plan(100, 90, 5, obs, np.zeros(800), 0.8,
                                            pose=(pose[0], float('inf'), pose[2]), v=0.5)
        self.assertEqual(float(cap.max()), 0.0)
        idxs, off, cap, info = planner.plan(100, 90, 5, obs, np.zeros(800), 0.8, pose=pose,
                                            v=0.5, dynamic_obstacles=[(1., 1., float('nan'), 0., .2)])
        self.assertEqual(float(cap.max()), 0.0)
        self.assertTrue(np.isfinite(off).all())


class Budget(unittest.TestCase):
    def test_twenty_random_two_box_scenes_plan_under_fifty_ms(self):
        path, planner, _ = circle_planner()
        rng = np.random.default_rng(7)
        worst = 0.0
        feasible = 0
        for _ in range(20):
            start = int(rng.integers(0, 800))
            boxes = []
            for k in range(2):
                idx = (start + int(rng.integers(15, 70))) % 800
                lat = float(rng.uniform(-0.7, 0.7))
                boxes.append(box_at(path, idx, lat, size=float(rng.uniform(0.2, 0.45))))
            obs = np.vstack(boxes)
            pose = pose_at(path, start, lat=float(rng.uniform(-0.1, 0.1)),
                           heading_err=float(rng.uniform(-0.15, 0.15)))
            t0 = time.perf_counter()
            idxs, off, cap, info = planner.plan(start, 90, 5, obs, np.zeros(800), 0.8,
                                                pose=pose, v=float(rng.uniform(0.2, 0.8)))
            worst = max(worst, 1000.0 * (time.perf_counter() - t0))
            self.assertTrue(np.isfinite(off).all() and np.isfinite(cap).all())
            self.assertLessEqual(float(cap.max()), 0.8 + 1e-9)
            if info and all(i['feasible'] for i in info):
                feasible += 1
                self.assertGreaterEqual(plan_clearance(planner, idxs, off, obs),
                                        planner.obs_clear[max(i['relax_stage'] for i in info)] - 1e-6)
        self.assertLess(worst, 50.0, worst)
        self.assertGreaterEqual(feasible, 14, feasible)


class SpeedCaps(unittest.TestCase):
    def test_backward_shaping_bounds_the_approach_speed(self):
        ds = np.full(40, 0.05)
        cap = np.full(40, 0.8)
        cap[25:] = 0.0
        out = fp.shape_caps_backward(cap, ds, 0.6)
        for j in range(1, 25):
            self.assertLessEqual(out[25 - j], math.sqrt(2 * 0.6 * 0.05 * j) + 1e-9)
        self.assertEqual(out[0], min(0.8, math.sqrt(2 * 0.6 * 0.05 * 25)))
        self.assertTrue(np.all(out[25:] == 0.0))

    def test_curvature_limits_the_cap_on_the_offset_path(self):
        path, planner, _ = circle_planner()
        obs = box_at(path, 140, -0.1, size=0.4)
        pose = pose_at(path, 100)
        idxs, off, cap, info = planner.plan(100, 90, 5, obs, np.zeros(800), 1.0, pose=pose, v=0.8)
        self.assertTrue(all(i['feasible'] for i in info))
        xy = planner._offset_xy(idxs, off)
        kap = np.abs(planner._curvature(xy, planner._headings(xy, idxs)))
        moving = np.abs(off) > 0.02
        self.assertTrue(np.all(cap[moving] <= np.sqrt(1.4 / np.maximum(kap[moving], 1e-6)) + 1e-9))


class DynamicGates(unittest.TestCase):
    def test_a_crossing_track_blocking_the_corridor_yields_before_its_sweep(self):
        path, planner, _ = circle_planner()
        pose = pose_at(path, 100)
        gate_idx = 140
        c = path['path_xy'][gate_idx] + path['path_normals'][gate_idx] * (-0.3)
        n = path['path_normals'][gate_idx]
        dyn = [(float(c[0]), float(c[1]), float(0.4 * n[0]), float(0.4 * n[1]), 0.2)]
        idxs, off, cap, info = planner.plan(100, 90, 5, np.zeros((0, 2)), np.zeros(800), 0.8,
                                            pose=pose, v=0.6, dynamic_obstacles=dyn)
        self.assertTrue(any(i['side'] == 'yield' for i in info))
        self.assertTrue(all(i['feasible'] for i in info))
        k_gate = list(idxs).index(gate_idx)
        self.assertEqual(float(cap[k_gate]), 0.0)
        self.assertGreater(float(cap[5]), 0.0)
        zero_from = int(np.argmax(cap <= 1e-9))
        self.assertGreater(k_gate - zero_from, 0)
        self.assertLess((k_gate - zero_from) * planner.mean_ds, 1.0)
        for k in range(5, zero_from):
            dist = (zero_from - k) * planner.mean_ds
            self.assertLessEqual(float(cap[k]), math.sqrt(2 * 0.6 * dist) + 1e-6)

    def test_a_shuttle_track_coming_head_on_is_passed_laterally(self):
        path, planner, _ = circle_planner()
        pose = pose_at(path, 100)
        gate_idx = 150
        c = path['path_xy'][gate_idx]
        h = float(path['path_heading'][gate_idx])
        dyn = [(float(c[0]), float(c[1]), -0.35 * math.cos(h), -0.35 * math.sin(h), 0.2)]
        idxs, off, cap, info = planner.plan(100, 90, 5, np.zeros((0, 2)), np.zeros(800), 0.8,
                                            pose=pose, v=0.6, dynamic_obstacles=dyn)
        self.assertTrue(info and all(i['feasible'] for i in info))
        self.assertFalse(any(i['side'] == 'yield' for i in info))
        self.assertGreater(float(np.abs(off).max()), 0.3)
        self.assertTrue(info[0]['dynamic'])
        self.assertGreater(float(cap.min()), 0.0)

    def test_a_same_direction_track_is_left_to_the_follow_logic(self):
        path, planner, _ = circle_planner()
        pose = pose_at(path, 100)
        gate_idx = 130
        c = path['path_xy'][gate_idx]
        h = float(path['path_heading'][gate_idx])
        dyn = [(float(c[0]), float(c[1]), 0.4 * math.cos(h), 0.4 * math.sin(h), 0.2)]
        idxs, off, cap, info = planner.plan(100, 90, 5, np.zeros((0, 2)), np.zeros(800), 0.8,
                                            pose=pose, v=0.6, dynamic_obstacles=dyn)
        self.assertEqual(info, [])
        self.assertEqual(float(np.abs(off).max()), 0.0)


def sweep_tracks(path, idx, lat, v_lat, r=0.2, static=False):
    c = path['path_xy'][idx] + path['path_normals'][idx] * lat
    n = path['path_normals'][idx]
    return [dict(id=7, x=float(c[0]), y=float(c[1]), vx=float(v_lat * n[0]), vy=float(v_lat * n[1]),
                 r=r, static=static)]


def teach_sweep(planner, path, idx, amp=0.8, speed=0.3, t0=0.0):
    t = t0
    lat = -amp
    direction = 1.0
    while t < t0 + 2.0 * (2.0 * amp / speed):
        planner.plan(idx - 60, 90, 5, np.zeros((0, 2)), np.zeros(800), 0.8,
                     pose=pose_at(path, idx - 60), v=0.5,
                     dynamic_tracks=sweep_tracks(path, idx, lat, direction * speed), now=t)
        t += 0.25
        lat += direction * speed * 0.25
        if abs(lat) >= amp:
            lat = max(-amp, min(amp, lat))
            direction = -direction
    return t


class SweepMemory(unittest.TestCase):
    def test_a_box_that_crossed_the_corridor_is_remembered_as_a_crossing_sweep(self):
        path, planner, _ = circle_planner()
        t = teach_sweep(planner, path, 160)
        self.assertEqual(len(planner.sweeps), 1)
        sw = planner.sweeps[0]
        self.assertLess(sw['lat_min'], -0.7)
        self.assertGreater(sw['lat_max'], 0.7)
        self.assertTrue(planner._crossing(sw))
        self.assertLessEqual(sw['ib'] - sw['ia'], 4)
        planner.plan(100, 90, 5, np.zeros((0, 2)), np.zeros(800), 0.8, pose=pose_at(path, 100),
                     v=0.5, dynamic_tracks=(), now=t + planner.sweep_memory + 1.0)
        self.assertEqual(planner.sweeps, [])

    def test_a_static_box_with_phantom_velocity_is_not_a_crossing_sweep(self):
        path, planner, _ = circle_planner()
        for k in range(12):
            planner.plan(100, 90, 5, box_at(path, 160, -0.3), np.zeros(800), 0.8,
                         pose=pose_at(path, 100), v=0.5,
                         dynamic_tracks=sweep_tracks(path, 160, -0.3, 0.15, static=True), now=0.25 * k)
        self.assertEqual(len(planner.sweeps), 1)
        self.assertFalse(planner._crossing(planner.sweeps[0]))
        idxs, off, cap, info = planner.plan(100, 90, 5, box_at(path, 160, -0.3), np.zeros(800), 0.8,
                                            pose=pose_at(path, 100), v=0.5,
                                            dynamic_tracks=sweep_tracks(path, 160, -0.3, 0.15, static=True),
                                            now=4.0)
        self.assertTrue(info and all(i['feasible'] for i in info))
        self.assertFalse(any(i['side'] == 'yield' for i in info))

    def test_the_box_parked_at_its_far_end_still_yields_instead_of_being_passed_as_static(self):
        path, planner, _ = circle_planner()
        t = teach_sweep(planner, path, 160)
        tracks = sweep_tracks(path, 160, -0.8, 0.0, static=True)
        idxs, off, cap, info = planner.plan(130, 90, 5, box_at(path, 160, -0.8), np.zeros(800), 0.8,
                                            pose=pose_at(path, 130), v=0.5, dynamic_tracks=tracks, now=t)
        self.assertTrue(any(i['side'] == 'yield' for i in info), info)
        k_gate = list(idxs).index(160)
        self.assertEqual(float(cap[k_gate]), 0.0)
        self.assertGreater(float(cap[5]), 0.0)
        self.assertGreaterEqual(float(off[k_gate - 12]), -0.2)
        self.assertGreaterEqual(planner.relax_stats.get('sweep_yield', 0), 1)

    def test_a_box_heading_for_the_far_wall_opens_a_timed_pass_on_the_other_side(self):
        path, planner, _ = circle_planner()
        t = teach_sweep(planner, path, 160)
        tracks = sweep_tracks(path, 160, -0.35, -0.3)
        start = 160 - int(round(1.2 / planner.mean_ds))
        idxs, off, cap, info = planner.plan(start, 90, 5, box_at(path, 160, -0.35), np.zeros(800), 0.8,
                                            pose=pose_at(path, start), v=0.5, dynamic_tracks=tracks, now=t)
        self.assertTrue(info and all(i['feasible'] for i in info), info)
        self.assertFalse(any(i['side'] == 'yield' for i in info))
        self.assertTrue(any(i.get('sweep') == 'pass' for i in info))
        k_gate = list(idxs).index(160)
        self.assertGreater(float(off[k_gate]), 0.1)
        self.assertGreater(float(cap[k_gate]), 0.0)
        self.assertLessEqual(float(cap[5:k_gate + 1].max()), planner.pass_speed + 1e-6)
        self.assertGreaterEqual(planner.relax_stats.get('sweep_pass', 0), 1)

    def test_a_box_coming_back_toward_the_lane_yields_and_a_lost_track_holds_briefly(self):
        path, planner, _ = circle_planner()
        t = teach_sweep(planner, path, 160)
        tracks = sweep_tracks(path, 160, 0.6, -0.3)
        idxs, off, cap, info = planner.plan(130, 90, 5, np.zeros((0, 2)), np.zeros(800), 0.8,
                                            pose=pose_at(path, 130), v=0.5, dynamic_tracks=tracks, now=t)
        self.assertTrue(any(i['side'] == 'yield' for i in info))
        idxs, off, cap, info = planner.plan(130, 90, 5, np.zeros((0, 2)), np.zeros(800), 0.8,
                                            pose=pose_at(path, 130), v=0.5, dynamic_tracks=(), now=t + 1.0)
        self.assertTrue(any(i['side'] == 'yield' for i in info))
        self.assertEqual(planner.relax_stats.get('sweep_yield_lost', 0), 1)
        idxs, off, cap, info = planner.plan(130, 90, 5, np.zeros((0, 2)), np.zeros(800), 0.8,
                                            pose=pose_at(path, 130), v=0.5, dynamic_tracks=(),
                                            now=t + planner.sweep_lost_hold + 1.0)
        self.assertFalse(any(i['side'] == 'yield' for i in info))

    def test_a_box_crossing_the_lane_just_ahead_yields_in_place_instead_of_holding(self):
        path, planner, _ = circle_planner()
        t = teach_sweep(planner, path, 160)
        tracks = sweep_tracks(path, 160, -0.3, 0.3)
        start = 160 - int(round(1.0 / planner.mean_ds))
        idxs, off, cap, info = planner.plan(start, 90, 5, box_at(path, 160, -0.3), np.zeros(800), 0.8,
                                            pose=pose_at(path, start, lat=-0.35), v=0.3,
                                            dynamic_tracks=tracks, now=t)
        self.assertTrue(info and all(i['feasible'] for i in info), info)
        self.assertTrue(any(i['side'] == 'yield' for i in info))
        k_gate = list(idxs).index(160)
        self.assertEqual(float(cap[k_gate]), 0.0)
        self.assertEqual(float(cap[k_gate - 10]), 0.0)

    def test_a_box_shuttling_along_the_path_is_not_a_crossing_sweep(self):
        path, planner, _ = circle_planner()
        t = 0.0
        s_off = -0.8
        direction = 1.0
        while t < 12.0:
            idx = 160 + int(round(s_off / planner.mean_ds))
            c = path['path_xy'][idx] + path['path_normals'][idx] * 0.25
            h = float(path['path_heading'][idx])
            tracks = [dict(id=3, x=float(c[0]), y=float(c[1]), vx=direction * 0.35 * math.cos(h),
                           vy=direction * 0.35 * math.sin(h), r=0.25, static=False)]
            planner.plan(100, 90, 5, np.zeros((0, 2)), np.zeros(800), 0.8, pose=pose_at(path, 100),
                         v=0.5, dynamic_tracks=tracks, now=t)
            t += 0.25
            s_off += direction * 0.35 * 0.25
            if abs(s_off) >= 0.8:
                direction = -direction
        self.assertEqual(len(planner.sweeps), 1)
        self.assertFalse(planner._crossing(planner.sweeps[0]))

    def test_a_predicted_crossing_right_ahead_does_not_stop_the_car_on_the_spot(self):
        path, planner, _ = circle_planner()
        gate_idx = 112
        pose = pose_at(path, 100)
        c = path['path_xy'][gate_idx] + path['path_normals'][gate_idx] * (-0.3)
        n = path['path_normals'][gate_idx]
        dyn = [(float(c[0]), float(c[1]), float(0.4 * n[0]), float(0.4 * n[1]), 0.2)]
        idxs, off, cap, info = planner.plan(100, 90, 5, np.zeros((0, 2)), np.zeros(800), 0.8,
                                            pose=pose, v=0.6, dynamic_obstacles=dyn)
        self.assertTrue(info)
        if any(i['side'] == 'yield' for i in info):
            self.assertGreater(float(cap[5]), 0.0)


class WallAwareSide(unittest.TestCase):
    def test_the_side_with_more_wall_room_wins_when_both_clear_the_obstacle(self):
        path = circle_path()
        path['left_b'] = np.full(800, 0.55)
        path['right_b'] = np.full(800, 1.45)
        checker = make_checker(path)
        _, fc = frenet_cfg()
        planner = fp.FrenetPlanner(checker.field, path, fc, BODY)
        planner.attach_checker(checker)
        obs = box_at(path, 160, -0.15, size=0.25)
        idxs, off, cap, info = planner.plan(100, 90, 5, obs, np.zeros(800), 0.8,
                                            pose=pose_at(path, 100), v=0.5)
        self.assertTrue(info and all(i['feasible'] for i in info), info)
        k_gate = list(idxs).index(160)
        self.assertLess(float(off[k_gate]), -0.3)
        self.assertGreaterEqual(min(i['wall_clear'] for i in info), 0.2)

    def test_wall_cost_terms_are_in_the_candidate_cost(self):
        _, fc = frenet_cfg()
        self.assertEqual(fc.get('wall_cost_ref_m', 0.25), 0.25)
        src = (RACE / 'frenet_planner.py').read_text()
        self.assertIn("self.wall_cost * max(0., self.wall_ref - wc)", src)


class NodeBuildsTheFrenetPlanner(unittest.TestCase):
    def setUp(self):
        import rclpy
        cfg = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
        cfg['topics']['cmd_vel'] = '/planner_v1_test/cmd_vel'
        cfg['race']['selfcheck']['require_limo_status'] = False
        bundle = circle_path()
        bundle['meta'] = {'a_lat_max': 1.4}
        bundle['field'] = make_checker(bundle).field
        bundle['odom_topic'] = '/planner_v1_test/odom'
        args = S(mode='unified', no_avoid=False, sim=False, gt_topic=None,
                 yes=True, force=False, laps=3, stall_timeout=0., duration=None,
                 speed_cap=None, map_name='test_track', threads=2, plan_slowdown=1)
        rclpy.init()
        n = rn.RaceNodeReal(S(sim=False, cfg=cfg), args, bundle)
        n.cmd_pub = FakePub()
        self.n, self.path = n, bundle
        self.addCleanup(rclpy.shutdown)
        self.addCleanup(n.destroy_node)
        self.addCleanup(n.kb.join, 1.)
        self.addCleanup(n.kb.stop)

    def test_the_node_always_builds_frenet_with_the_checker_attached(self):
        n = self.n
        self.assertIsInstance(n.planner, fp.FrenetPlanner)
        self.assertEqual(n.planner_kind, 'frenet')
        self.assertIs(n.planner.checker, n.checker)
        self.assertAlmostEqual(n.planner.ramp_in_m, 2.0)
        self.assertAlmostEqual(n.planner.a_lat, 1.4)

    def test_smooth_rejoin_drives_only_while_the_final_sweep_is_clear(self):
        n = self.n
        pose = pose_at(self.path, 100, lat=-0.956)
        now = rn.time.time()
        n.map_pose = lambda: (pose, 0.)
        n.started = n.initialized = True
        n.start_time = n.lap_start = n.last_odom_t = n.last_scan_t = now
        n.start_idx = n.nearest_idx = 100
        result = n.planner.smooth_rejoin(100, 90, 5, np.empty((0, 2)), n.offset_full, pose, 0.,
                                          n.speed_max, n.rejoin_cfg, False)
        idxs, off, cap, info = result
        self.assertTrue(info[0]['feasible'])
        rollout_calls = []
        rollout = n.checker.rollout_fast

        def track_rollout(*args, **kwargs):
            rollout_calls.append((args[1], kwargs['v_target']))
            return rollout(*args, **kwargs)

        n.checker.rollout_fast = track_rollout
        n.plan = rn.build_snapshot(n.n_path, idxs, off, cap, n.speed_max, {'action': 'none'},
                                   now, now, now, info)
        n.v_meas = n.rejoin_speed
        n.control_step()
        self.assertGreater(n.last_cmd[0], 0.)
        self.assertLessEqual(n.last_cmd[0], n.rejoin_speed)
        self.assertEqual(rollout_calls, [(n.rejoin_speed, None)])
        n.plan = rn.build_snapshot(n.n_path, idxs, off, cap, n.speed_max, {'action': 'none'},
                                   now, now, now, info, obs_pts=np.array([pose[:2]]))
        n.v_meas = 0.0
        n.control_step()
        self.assertEqual(n.last_cmd, (0., 0.))
        self.assertIn('rejoin_actual_blocked', n.stop_reasons)
        self.assertEqual(rollout_calls[1:], [(n.rejoin_speed, None), (0.0, n.rejoin_speed)])


if __name__ == '__main__':
    unittest.main()
