#!/usr/bin/env python3
"""real-v2 regressions: lap plausibility, speed cap, late status, launcher signals."""
import ast
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import types
import unittest

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag'), str(RACE / 'tests')]
import race_node_real as rn
import diaglib
from test_safety import FakePub, circle_path, make_checker

S = types.SimpleNamespace


def node_args(**kw):
    args = dict(mode='q1', allow_reverse=False, no_avoid=False, sim=False, gt_topic=None,
                yes=True, force=False, laps=3, stall_timeout=0., duration=None,
                speed_cap=None, map_name='test_track', threads=2, plan_slowdown=1)
    args.update(kw)
    return S(**args)


def make_node(args, speed_max=1.):
    import rclpy
    cfg = yaml.safe_load((RACE.parent / 'config/default_PRO.yaml').read_text())
    cfg['topics']['cmd_vel'] = '/real_v2_test/cmd_vel'
    cfg['race']['selfcheck']['require_limo_status'] = False
    cfg['race']['modes']['q1']['speed_max'] = speed_max
    bundle = circle_path()
    bundle['meta'] = {'a_lat_max': 1.4}
    bundle['field'] = make_checker(bundle).field
    bundle['odom_topic'] = '/real_v2_test/odom'
    rclpy.init()
    n = rn.RaceNodeReal(S(sim=False, cfg=cfg), args, bundle)
    n.cmd_pub = FakePub()
    return n


def close_node(n):
    import rclpy
    n.kb.stop()
    n.kb.join(1.)
    n.destroy_node()
    rclpy.shutdown()


def prime_running(n, pose):
    n.map_pose = lambda: (pose, 0.)
    n.started = n.initialized = True
    n.last_odom_t = rn.time.time()
    n.start_time = n.lap_start = rn.time.time()
    n.start_idx = 0
    n.plan = rn.build_snapshot(800, np.arange(800), np.zeros(800), np.full(800, .35), 1.,
                               {'action': 'none'}, rn.time.time(), rn.time.time(),
                               rn.time.time(), [])
    n.last_scan_t = rn.time.time()
    n.stuck_tick = lambda *a: False
    n.rejoin_tick = lambda *a: None


class LapPlausibility(unittest.TestCase):
    def test_floor_is_half_the_lap_at_the_speed_limit(self):
        self.assertAlmostEqual(rn.lap_time_floor(43., 1., .5), 21.5)
        self.assertAlmostEqual(rn.lap_time_floor(43., .2, .5), 107.5)
        self.assertEqual(rn.lap_time_floor(43., 0., .5), 0.)
        self.assertEqual(rn.lap_time_floor(float('nan'), 1., .5), 0.)

    def test_a_jump_lap_is_rejected_and_does_not_finish_the_run(self):
        n = make_node(node_args(laps=1))
        try:
            pose = [*n.path_xy[0], float(n.path_heading[0])]
            prime_running(n, pose)
            n.progress = n.n_path
            n.lap_start = rn.time.time() - 2.
            n.control_step()
            self.assertEqual(n.lap_count, 0)
            self.assertEqual(len(n.laps_rejected), 1)
            self.assertFalse(n.finished)
            self.assertLess(n.progress, n.n_path)
            self.assertTrue(any('lap rejected' in e['msg'] for e in n.events))
            self.assertGreater(n.last_cmd[0], 0.)
        finally:
            close_node(n)

    def test_a_plausible_lap_still_counts_and_finishes(self):
        n = make_node(node_args(laps=1))
        try:
            pose = [*n.path_xy[0], float(n.path_heading[0])]
            prime_running(n, pose)
            n.progress = n.n_path
            n.lap_start = rn.time.time() - 2. * n.lap_min_s - 1.
            n.control_step()
            self.assertEqual(n.lap_count, 1)
            self.assertEqual(n.laps_rejected, [])
            self.assertTrue(n.finished)
            self.assertEqual(n.last_cmd, (0., 0.))
        finally:
            close_node(n)


if __name__ == '__main__':
    unittest.main()
