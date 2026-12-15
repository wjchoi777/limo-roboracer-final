#!/usr/bin/env python3
"""C6 must not creep up behind a car that is only briefly stopped.

A rival that stops for 4 s becomes a static track, the planner builds a gate
it cannot pass, and blocked/no_plan was then the only stop reason - which is
exactly C6's trigger. Measured: 25-26 creep engagements per stop-and-go run
and a 0.311 m gap to the rival. Following belongs to the dynamic guard; after
vehicle_moved_s the track is treated as scenery and C6 may creep again.
"""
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


def node(**kw):
    n = types.SimpleNamespace(
        bcreep_enable=True, bcreep_after_s=1.0, bcreep_speed=0.1,
        bcreep_scan_clear=0.30, bcreep_max_s=10.0, bcreep_progress_m=0.15,
        bcreep_vehicle_skip=True, bcreep_vehicle_moved_s=5.0,
        bcreep_vehicle_range=2.0, bcreep_vehicle_size=0.20,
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


def snap(scan=((5.0, 0.0),), vehicles=()):
    return types.SimpleNamespace(
        scan_pts=np.asarray(scan, dtype=float).reshape(-1, 2), vehicles=tuple(vehicles))


def tick(n, now, pose=(0.0, 0.0, 0.0), s=None, v=0.0, reasons=('blocked',)):
    return rn.RaceNodeReal.blocked_creep_tick(n, now, pose, s or snap(), v, list(reasons))


class ACarAheadStopsTheCreep(unittest.TestCase):
    def test_a_rival_that_just_stopped_keeps_the_creep_off(self):
        n = node()
        s = snap(vehicles=[(1.2, 0.0, 0.37, 1.0)])
        tick(n, 100.0, s=s)
        v, reasons = tick(n, 101.1, s=s)
        self.assertEqual(v, 0.0)
        self.assertFalse(n.bcreep_active)
        self.assertIn('creep_vehicle_ahead', reasons)
        self.assertEqual(n.bcreep_refused['vehicle_ahead'], 1)

    def test_a_moving_rival_keeps_the_creep_off(self):
        n = node()
        s = snap(vehicles=[(1.2, 0.0, 0.37, 0.0)])
        tick(n, 100.0, s=s)
        self.assertEqual(tick(n, 101.1, s=s)[0], 0.0)

    def test_after_the_wait_it_is_scenery_and_the_creep_runs(self):
        n = node()
        s = snap(vehicles=[(1.2, 0.0, 0.37, 5.2)])
        tick(n, 100.0, s=s)
        v, reasons = tick(n, 101.1, s=s)
        self.assertAlmostEqual(v, 0.1)
        self.assertTrue(n.bcreep_active)
        self.assertEqual(reasons, [])

    def test_a_car_beside_the_corridor_is_not_ahead(self):
        n = node()
        s = snap(vehicles=[(1.2, 1.0, 0.37, 1.0)])
        tick(n, 100.0, s=s)
        self.assertAlmostEqual(tick(n, 101.1, s=s)[0], 0.1)

    def test_a_car_behind_is_not_ahead(self):
        n = node()
        s = snap(vehicles=[(-1.2, 0.0, 0.37, 1.0)])
        tick(n, 100.0, s=s)
        self.assertAlmostEqual(tick(n, 101.1, s=s)[0], 0.1)

    def test_a_car_further_than_the_range_does_not_count(self):
        n = node()
        s = snap(vehicles=[(2.6, 0.0, 0.37, 1.0)])
        tick(n, 100.0, s=s)
        self.assertAlmostEqual(tick(n, 101.1, s=s)[0], 0.1)

    def test_a_speck_does_not_count(self):
        n = node()
        s = snap(vehicles=[(1.2, 0.0, 0.15, 1.0)])
        tick(n, 100.0, s=s)
        self.assertAlmostEqual(tick(n, 101.1, s=s)[0], 0.1)

    def test_the_corridor_follows_the_heading(self):
        n = node()
        s = snap(scan=((0.0, 5.0),), vehicles=[(0.0, 1.2, 0.37, 1.0)])
        tick(n, 100.0, pose=(0.0, 0.0, math.pi / 2), s=s)
        self.assertEqual(tick(n, 101.1, pose=(0.0, 0.0, math.pi / 2), s=s)[0], 0.0)

    def test_the_switch_turns_the_exception_off(self):
        n = node(bcreep_vehicle_skip=False)
        s = snap(vehicles=[(1.2, 0.0, 0.37, 1.0)])
        tick(n, 100.0, s=s)
        self.assertAlmostEqual(tick(n, 101.1, s=s)[0], 0.1)

    def test_an_old_snapshot_without_vehicles_still_creeps(self):
        n = node()
        s = types.SimpleNamespace(scan_pts=np.array([[5.0, 0.0]]))
        tick(n, 100.0, s=s)
        self.assertAlmostEqual(tick(n, 101.1, s=s)[0], 0.1)


class SnapshotCarriesTheVehicles(unittest.TestCase):
    src = (RACE / 'race_node_real.py').read_text()

    def test_the_snapshot_has_a_vehicles_field(self):
        self.assertIn("'vehicles'", self.src)
        self.assertIn('vehicle_snapshot(', self.src)

    def test_only_tracks_that_moved_are_listed(self):
        T = types.SimpleNamespace
        tracks = [
            # a rival that drove and has been standing for 5 s
            T(confirmed=True, static=True, slow_since=95.0, displacement=3.0,
              motion_hint=False, size=np.array([0.37, 0.31]), x=np.array([1., 2., 0., 0.])),
            # a rival still moving
            T(confirmed=True, static=False, slow_since=None, displacement=1.0,
              motion_hint=True, size=np.array([0.4, 0.3]), x=np.array([3., 4., .5, 0.])),
            # a box: never moved, so it is scenery whatever its size
            T(confirmed=True, static=True, slow_since=99.0, displacement=0.02,
              motion_hint=False, size=np.array([0.42, 0.42]), x=np.array([5., 6., 0., 0.])),
            # a small corner seen once
            T(confirmed=True, static=True, slow_since=99.0, displacement=1.0,
              motion_hint=False, size=np.array([0.1, 0.1]), x=np.array([6., 6., 0., 0.])),
            # not confirmed yet
            T(confirmed=False, static=False, slow_since=None, displacement=2.0,
              motion_hint=True, size=np.array([0.5, 0.5]), x=np.array([7., 8., 0., 0.]))]
        out = rn.vehicle_snapshot(tracks, 100.0, 0.20)
        self.assertEqual(len(out), 2)
        self.assertEqual(out[0], (1.0, 2.0, 0.37, 5.0))
        self.assertEqual(out[1], (3.0, 4.0, 0.4, 0.0))

    def test_a_partly_seen_rival_still_counts(self):
        T = types.SimpleNamespace
        out = rn.vehicle_snapshot([T(confirmed=True, static=True, slow_since=99.5,
                                     displacement=2.0, motion_hint=False,
                                     size=np.array([0.24, 0.21]),
                                     x=np.array([1.0, 1.0, 0.0, 0.0]))], 100.0, 0.20)
        self.assertEqual(len(out), 1)
        self.assertAlmostEqual(out[0][3], 0.5)


class ConfigValues(unittest.TestCase):
    def test_both_configs_carry_the_exception(self):
        for name, cfg in (('PRO', CFG), ('LIMO1', CFG1)):
            bc = cfg['race']['obs2']['blocked_creep']
            self.assertEqual(bc['vehicle_skip'], 1, name)
            self.assertEqual(bc['vehicle_moved_s'], 3.0 if name == 'PRO' else 5.0, name)
            self.assertEqual(bc['vehicle_range_m'], 2.0, name)
            self.assertEqual(bc['vehicle_size_m'], 0.20, name)
            self.assertEqual(bc['vehicle_moved_disp_m'], 0.30, name)


if __name__ == '__main__':
    unittest.main()
