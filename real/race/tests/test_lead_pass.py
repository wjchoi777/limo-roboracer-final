#!/usr/bin/env python3
"""Lead-vehicle passing: the gate is optional, margins stay at stage 0, and no lead ever stops the car."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag'), str(RACE / 'tests')]
import frenet_planner as fp
import obstacles as ob
import racelib as rl
import types

from test_safety import circle_path, make_checker

S = types.SimpleNamespace

BODY = {'length': 0.37, 'width': 0.31}
R = 8.0


def base_cfg(**lead):
    cfg = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
    fc = dict(cfg['race']['obs2']['frenet'])
    fc.update(kappa_max=2.0, a_lat_max=1.4, a_long_max=0.6)
    fc['lead'] = dict(fc.get('lead', {}) or {})
    fc['lead'].update(lead)
    return cfg, fc


def make_planner(half_width=1.0, **lead):
    cfg, fc = base_cfg(**lead)
    path = circle_path(r=R)
    path['left_b'] = np.full(len(path['path_xy']), half_width)
    path['right_b'] = np.full(len(path['path_xy']), half_width)
    free = np.ones((600, 600), dtype=bool)
    field = rl.WallField(free, 0.05, (-15.0, -15.0), max_dist=2.0)
    planner = fp.FrenetPlanner(field, path, fc, BODY,
                               plan_cfg=dict(cfg['race']['obs2']['plan']))
    planner.attach_checker(make_checker(path))
    return planner, path


def lead_object(path, start_idx, ahead_m, speed, lateral=0.0, moved=2.0, static=False):
    ds = float(path['path_ds'][0])
    i = int(start_idx + round(ahead_m / ds)) % len(path['path_xy'])
    x, y = path['path_xy'][i] + path['path_normals'][i] * lateral
    h = float(path['path_heading'][i])
    return dict(id=1, x=float(x), y=float(y), vx=speed * math.cos(h), vy=speed * math.sin(h),
                r=0.22, static=static, disp=moved)


def as_tuple(obj):
    return (obj['x'], obj['y'], obj['vx'], obj['vy'], obj['r'])


def run(planner, path, start_idx, objs, speed_max=1.0, prev=None, now=100.0):
    n = len(path['path_xy'])
    prev = np.zeros(n) if prev is None else prev
    pose = (float(path['path_xy'][start_idx, 0]), float(path['path_xy'][start_idx, 1]),
            float(path['path_heading'][start_idx]))
    return planner.plan(start_idx, 110, 5, np.zeros((0, 2)), prev, speed_max,
                        pose=pose, v=speed_max, kappa0=0.0, static_obs=np.zeros((0, 2)),
                        dynamic_obstacles=[as_tuple(o) for o in objs], obstacle_age=0.0,
                        dynamic_tracks=objs, now=now)


def rival_clearance(path, idxs, off, obj, body=BODY):
    pts = ob.box_outline(obj['x'], obj['y'], 0.37, 0.31, n=6)
    best = 9.9
    for k, i in enumerate(idxs):
        x = path['path_xy'][i, 0] + path['path_normals'][i, 0] * off[k]
        y = path['path_xy'][i, 1] + path['path_normals'][i, 1] * off[k]
        fpt = ob.footprint(x, y, float(path['path_heading'][i]), body['length'], body['width'], n_side=4)
        d = float(np.sqrt(((fpt[:, None, :] - pts[None, :, :]) ** 2).sum(axis=2)).min())
        best = min(best, d)
    return best



def plan_room(planner, path):
    run(planner, path, 100, [lead_object(path, 100, 2.5, 0.5)])
    return planner.relax_stats.get('lead_gate', 0)


def path_of():
    _, path = make_planner()
    return path


def plan_with(enable, objs, half_width=1.0, start=100, speed_max=1.0):
    planner, path = make_planner(half_width=half_width, enable=enable)
    idxs, off, cap, info = run(planner, path, start, objs, speed_max=speed_max)
    return off, cap, dict(planner.relax_stats)

class PathPrediction(unittest.TestCase):
    def guard(self, predict):
        cfg = dict(base_cfg()[0]['race']['obs2']['dynamic'])
        cfg['predict_along_path'] = 1 if predict else 0
        path = circle_path(r=R)
        return ob.DynamicGuard(path, cfg, BODY), path

    def test_the_switch_decides_whether_the_predictor_exists(self):
        self.assertIsNone(self.guard(False)[0].predictor)
        self.assertIsNotNone(self.guard(True)[0].predictor)

    def test_a_car_on_the_circuit_is_carried_along_it_not_off_the_tangent(self):
        guard, path = self.guard(True)
        i = 100
        x, y = path['path_xy'][i]
        h = float(path['path_heading'][i])
        obj = np.array([[x, y, 0.5 * math.cos(h), 0.5 * math.sin(h), 0.22]])
        ts = np.array([0.0, 1.0, 2.0, 3.0])
        px, py = guard.predictor(obj, ts)
        lat = []
        for k in range(len(ts)):
            j = int(np.argmin(((path['path_xy'] - [px[k, 0], py[k, 0]]) ** 2).sum(axis=1)))
            d = math.hypot(px[k, 0] - path['path_xy'][j, 0], py[k, 0] - path['path_xy'][j, 1])
            lat.append(d)
        self.assertLess(max(lat), 0.05)
        straight = math.hypot(x + 3.0 * 0.5 * math.cos(h) - R * 0.0, 0.0)
        j = int(np.argmin(((path['path_xy'] - [x + 3.0 * 0.5 * math.cos(h),
                                               y + 3.0 * 0.5 * math.sin(h)]) ** 2).sum(axis=1)))
        off = math.hypot(x + 3.0 * 0.5 * math.cos(h) - path['path_xy'][j, 0],
                         y + 3.0 * 0.5 * math.sin(h) - path['path_xy'][j, 1])
        self.assertGreater(off, 0.05)

    def test_something_crossing_the_track_keeps_the_straight_line(self):
        guard, path = self.guard(True)
        i = 100
        x, y = path['path_xy'][i]
        h = float(path['path_heading'][i]) + math.pi / 2
        obj = np.array([[x, y, 0.5 * math.cos(h), 0.5 * math.sin(h), 0.22]])
        ts = np.array([0.0, 2.0])
        px, py = guard.predictor(obj, ts)
        self.assertAlmostEqual(px[1, 0], x + 2.0 * 0.5 * math.cos(h), places=6)
        self.assertAlmostEqual(py[1, 0], y + 2.0 * 0.5 * math.sin(h), places=6)

    def test_the_travelled_direction_beats_a_noisy_velocity(self):
        guard, path = self.guard(True)
        i = 100
        x, y = path['path_xy'][i]
        h = float(path['path_heading'][i])
        back = (x - 1.0 * math.cos(h), y - 1.0 * math.sin(h))
        noisy = (0.5 * math.cos(h + 1.2), 0.5 * math.sin(h + 1.2))
        short = np.array([[x, y, noisy[0], noisy[1], 0.22, x - 0.05, y]])
        full = np.array([[x, y, noisy[0], noisy[1], 0.22, back[0], back[1]]])
        ts = np.array([0.0, 2.0])
        sx, sy = guard.predictor(short, ts)
        fx, fy = guard.predictor(full, ts)
        self.assertAlmostEqual(sx[1, 0], x + 2.0 * noisy[0], places=6)
        j = int(np.argmin(((path['path_xy'] - [fx[1, 0], fy[1, 0]]) ** 2).sum(axis=1)))
        self.assertLess(math.hypot(fx[1, 0] - path['path_xy'][j, 0],
                                   fy[1, 0] - path['path_xy'][j, 1]), 0.05)

    def test_a_standing_object_is_left_where_it_is(self):
        guard, path = self.guard(True)
        x, y = path['path_xy'][100]
        obj = np.array([[x, y, 0.0, 0.0, 0.22]])
        px, py = guard.predictor(obj, np.array([0.0, 2.0]))
        self.assertAlmostEqual(px[1, 0], x, places=9)
        self.assertAlmostEqual(py[1, 0], y, places=9)

    def test_the_two_predictions_differ_and_none_is_the_old_one(self):
        guard, path = self.guard(True)
        i = 150
        x, y = path['path_xy'][i]
        h = float(path['path_heading'][i])
        obj = [(x, y, 0.5 * math.cos(h), 0.5 * math.sin(h), 0.22)]
        traj = [(t, float(path['path_xy'][(i - 20 + int(round(t * 10))) % len(path['path_xy'])][0]),
                 float(path['path_xy'][(i - 20 + int(round(t * 10))) % len(path['path_xy'])][1]),
                 float(path['path_heading'][(i - 20 + int(round(t * 10))) % len(path['path_xy'])]))
                for t in np.arange(0.0, 2.01, 0.1)]
        line = ob.moving_trajectory_safety(traj, obj, BODY['length'], BODY['width'], 0.18)
        along = ob.moving_trajectory_safety(traj, obj, BODY['length'], BODY['width'], 0.18,
                                            predict=guard.predictor)
        self.assertNotAlmostEqual(along[1], line[1], places=3)
        self.assertEqual(ob.moving_trajectory_safety(traj, obj, BODY['length'], BODY['width'],
                                                     0.18, predict=None), line)
        self.assertGreater(along[1], 0.0)


class LeadPass(unittest.TestCase):
    def test_off_by_default_a_slower_lead_is_not_a_gate(self):
        planner, path = make_planner()
        self.assertFalse(planner.lead_enable)
        idxs, off, cap, info = run(planner, path, 100, [lead_object(path, 100, 2.5, 0.5)])
        self.assertLess(float(np.abs(off).max()), 0.02)
        self.assertGreater(float(np.min(cap)), 0.99)

    def test_enabled_it_plans_a_line_past_the_lead(self):
        planner, path = make_planner(enable=1)
        obj = lead_object(path, 100, 2.5, 0.5)
        idxs, off, cap, info = run(planner, path, 100, [obj])
        self.assertGreater(float(np.abs(off).max()), 0.2)
        self.assertGreater(float(np.min(cap)), 0.0)
        self.assertGreaterEqual(rival_clearance(path, idxs, off, obj), 0.26)
        self.assertEqual(planner.relax_stats.get('lead_gate', 0) > 0, True)

    def test_a_lead_that_is_not_slow_enough_is_left_alone(self):
        planner, path = make_planner(enable=1)
        idxs, off, cap, info = run(planner, path, 100, [lead_object(path, 100, 2.5, 0.9)])
        self.assertLess(float(np.abs(off).max()), 0.02)
        self.assertIsNone(planner.lead_backoff_cap)

    def test_out_of_range_lead_is_left_alone(self):
        planner, path = make_planner(enable=1)
        idxs, off, cap, info = run(planner, path, 100, [lead_object(path, 100, 4.0, 0.5)])
        self.assertLess(float(np.abs(off).max()), 0.02)

    def test_a_narrow_corridor_never_stops_the_car_for_a_lead(self):
        planner, path = make_planner(half_width=0.35, enable=1)
        idxs, off, cap, info = run(planner, path, 100, [lead_object(path, 100, 2.5, 0.5)])
        self.assertGreater(float(np.min(cap)), 0.0)
        self.assertLess(float(np.abs(off).max()), 0.02)
        self.assertGreater(planner.relax_stats.get('lead_no_lane', 0)
                           + planner.relax_stats.get('lead_backoff_no_room', 0), 0)

    def test_a_close_lead_backs_off_to_open_the_gap(self):
        planner, path = make_planner(enable=1)
        idxs, off, cap, info = run(planner, path, 100, [lead_object(path, 100, 1.0, 0.5)])
        self.assertLess(float(np.abs(off).max()), 0.02)
        self.assertLessEqual(float(np.max(cap)), 0.5)
        self.assertGreater(float(np.max(cap)), 0.0)

    def test_backoff_is_not_forever(self):
        planner, path = make_planner(enable=1, backoff_max_s=2.0)
        obj = lead_object(path, 100, 1.0, 0.5)
        run(planner, path, 100, [obj], now=100.0)
        idxs, off, cap, info = run(planner, path, 100, [obj], now=104.0)
        self.assertGreater(float(np.min(cap)), 0.99)
        idxs, off, cap, info = run(planner, path, 100, [obj], now=104.5)
        self.assertGreater(float(np.min(cap)), 0.99)

    def test_backoff_off_keeps_the_speed(self):
        planner, path = make_planner(enable=1, backoff=0)
        idxs, off, cap, info = run(planner, path, 100, [lead_object(path, 100, 1.0, 0.5)])
        self.assertGreater(float(np.min(cap)), 0.99)

    def test_once_alongside_the_gate_stays_until_the_lead_is_behind(self):
        planner, path = make_planner(enable=1)
        far = lead_object(path, 100, 2.5, 0.5)
        idxs, off, cap, info = run(planner, path, 100, [far], now=100.0)
        self.assertGreater(float(np.abs(off).max()), 0.2)
        level = lead_object(path, 100, 0.2, 0.5)
        idxs, off, cap, info = run(planner, path, 100, [level], now=100.3)
        self.assertGreater(planner.relax_stats.get('lead_gate', 0), 1)
        self.assertIsNone(planner.lead_backoff_cap)
        behind = lead_object(path, 100, -1.5, 0.5)
        idxs, off, cap, info = run(planner, path, 100, [behind], now=100.6)
        self.assertGreater(float(np.min(cap)), 0.0)

    def test_a_lead_pass_is_never_planned_on_a_relaxed_margin(self):
        planner, path = make_planner(half_width=0.62, enable=1)
        obj = lead_object(path, 100, 2.5, 0.5)
        idxs, off, cap, info = run(planner, path, 100, [obj])
        for item in info:
            if item.get('lead'):
                self.assertEqual(item.get('relax_stage'), 0)
                self.assertGreaterEqual(item['obs_clear'], planner.obs_clear[0])
        if planner.relax_stats.get('lead_dropped_for_relaxed_margin', 0):
            self.assertFalse(any(i.get('lead') for i in info))

    def test_the_offset_is_held_past_the_lead_when_asked(self):
        short, path = make_planner(enable=1)
        idxs, off, cap, info = run(short, path, 100, [lead_object(path, 100, 2.5, 0.5)])
        a = [i for i in info if i.get('lead')][0]
        long, path2 = make_planner(enable=1, hold_ahead_m=2.0)
        idxs2, off2, cap2, info2 = run(long, path2, 100, [lead_object(path2, 100, 2.5, 0.5)])
        b = [i for i in info2 if i.get('lead')][0]
        self.assertGreater((b['idx_b'] - b['idx_a']) % len(path2['path_xy']),
                           (a['idx_b'] - a['idx_a']) % len(path['path_xy']))

    def test_a_corner_can_be_ruled_out_for_passing(self):
        planner, path = make_planner(enable=1, kappa_max=0.05)
        obj = lead_object(path, 100, 2.5, 0.5)
        idxs, off, cap, info = run(planner, path, 100, [obj])
        self.assertEqual(planner.relax_stats.get('lead_gate', 0), 0)
        self.assertGreater(planner.relax_stats.get('lead_corner', 0), 0)
        self.assertGreater(float(np.min(cap)), 0.0)

    def test_extra_room_can_be_demanded_before_passing(self):
        planner, path = make_planner(enable=1)
        self.assertGreater(plan_room(planner, path), 0)
        tight, path2 = make_planner(enable=1, room_slack_m=0.30)
        self.assertEqual(plan_room(tight, path2), 0)

    def test_a_ghost_track_that_never_moved_is_not_passed(self):
        planner, path = make_planner(enable=1)
        ghost = lead_object(path, 100, 2.5, 0.5, moved=0.1)
        idxs, off, cap, info = run(planner, path, 100, [ghost])
        self.assertEqual(planner.relax_stats.get('lead_gate', 0), 0)
        self.assertLess(float(np.abs(off).max()), 0.02)
        self.assertGreater(float(np.min(cap)), 0.99)

    def test_a_track_the_tracker_still_calls_static_is_not_passed(self):
        planner, path = make_planner(enable=1)
        box = lead_object(path, 100, 2.5, 0.5, static=True)
        idxs, off, cap, info = run(planner, path, 100, [box])
        self.assertEqual(planner.relax_stats.get('lead_gate', 0), 0)

    def test_a_lead_behind_us_is_not_a_gate_any_more(self):
        planner, path = make_planner(enable=1)
        idxs, off, cap, info = run(planner, path, 100, [lead_object(path, 100, -1.0, 0.5)])
        self.assertEqual(planner.relax_stats.get('lead_gate', 0), 0)
        self.assertLess(float(np.abs(off).max()), 0.02)

    def test_an_oncoming_car_behaves_exactly_as_before(self):
        obj = lead_object(path_of(), 100, 2.5, 0.5)
        against = dict(obj, vx=-obj['vx'], vy=-obj['vy'])
        off_on, cap_on, stats_on = plan_with(enable=1, objs=[against])
        off_off, cap_off, _ = plan_with(enable=0, objs=[against])
        self.assertEqual(stats_on.get('lead_gate', 0), 0)
        self.assertTrue(np.allclose(off_on, off_off))
        self.assertTrue(np.allclose(cap_on, cap_off))

    def test_a_slower_lead_does_not_change_a_second_static_free_window(self):
        off_on, cap_on, stats_on = plan_with(enable=1, objs=[])
        off_off, cap_off, _ = plan_with(enable=0, objs=[])
        self.assertTrue(np.allclose(off_on, off_off))
        self.assertTrue(np.allclose(cap_on, cap_off))


if __name__ == '__main__':
    unittest.main(verbosity=2)
