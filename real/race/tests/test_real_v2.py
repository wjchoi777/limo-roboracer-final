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


class SpeedCap(unittest.TestCase):
    def test_cap_lowers_but_never_raises_and_refuses_bad_values(self):
        self.assertAlmostEqual(rn.apply_speed_cap(1., .2), .2)
        self.assertAlmostEqual(rn.apply_speed_cap(1., None), 1.)
        self.assertAlmostEqual(rn.apply_speed_cap(1., 1.), 1.)
        for bad in (1.2, 0., -.1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                rn.apply_speed_cap(1., bad)

    def test_cap_flows_into_the_node_speed_profile_and_report(self):
        n = make_node(node_args(speed_cap=.25), speed_max=1.)
        try:
            self.assertAlmostEqual(n.speed_max, .25)
            self.assertLessEqual(float(n.path_speed.max()), .25 + 1e-9)
            self.assertLessEqual(n.avoid_speed, .25 + 1e-9)
            pose = [*n.path_xy[0], float(n.path_heading[0])]
            prime_running(n, pose)
            n.plan = rn.build_snapshot(800, np.arange(800), np.zeros(800), np.full(800, 1.),
                                       1., {'action': 'none'}, rn.time.time(),
                                       rn.time.time(), rn.time.time(), [])
            n.control_step()
            self.assertGreater(n.last_cmd[0], 0.)
            self.assertLessEqual(n.last_cmd[0], .25 + 1e-9)
            out = tempfile.mkdtemp()
            report = rn.summarize(S(model='PRO', host='h', cfg_path='c', sim=False,
                                    path=lambda name: os.path.join(out, name)),
                                  n.args, n)
            self.assertAlmostEqual(report['speed_cap'], .25)
            self.assertAlmostEqual(report['speed_max'], .25)
        finally:
            close_node(n)

    def test_cli_refuses_a_cap_above_the_mode_limit(self):
        with self.assertRaises(SystemExit):
            rn.resolve_mode_speed({'speed_max': .8}, {'speed_max_mps': 1.}, 1.2)
        self.assertAlmostEqual(rn.resolve_mode_speed({'speed_max': .8}, {}, .3), .3)
        self.assertAlmostEqual(rn.resolve_mode_speed({}, {'speed_max_mps': 1.}, None), 1.)


class LateVehicleStatus(unittest.TestCase):
    def make(self):
        n = S(status_type=None, cfg={'topics': {'limo_status': '/limo_status'}},
              created=[], logged=[], _status_retry_t=float('-inf'))
        n.log = n.logged.append
        n.create_subscription = lambda *a, **k: n.created.append(a)
        n.on_status = lambda m: None
        n.message_type_for = lambda name: ('type', name)
        return n

    def test_subscribes_once_the_topic_appears_and_rate_limits_retries(self):
        n = self.make()
        n.get_topic_names_and_types = lambda: []
        self.assertFalse(rn.RaceNodeReal.ensure_status_subscription(n, now=10.))
        n.get_topic_names_and_types = lambda: [('/limo_status', ['limo_msgs/msg/LimoStatus'])]
        self.assertFalse(rn.RaceNodeReal.ensure_status_subscription(n, now=11.))
        self.assertEqual(n.created, [])
        self.assertTrue(rn.RaceNodeReal.ensure_status_subscription(n, now=12.5))
        self.assertEqual(n.status_type, 'limo_msgs/msg/LimoStatus')
        self.assertEqual(len(n.created), 1)
        self.assertTrue(rn.RaceNodeReal.ensure_status_subscription(n, now=20.))
        self.assertEqual(len(n.created), 1)

    def test_an_unimportable_message_type_does_not_raise(self):
        n = self.make()
        n.get_topic_names_and_types = lambda: [('/limo_status', ['limo_msgs/msg/LimoStatus'])]
        def boom(name):
            raise ImportError('limo_msgs not sourced')
        n.message_type_for = boom
        self.assertFalse(rn.RaceNodeReal.ensure_status_subscription(n, now=0.))
        self.assertIsNone(n.status_type)
        self.assertTrue(any('limo_msgs' in m for m in n.logged))

    def test_control_step_retries_while_waiting_to_start(self):
        n = make_node(node_args())
        try:
            calls = []
            n.ensure_status_subscription = lambda now=None: calls.append(now)
            n.map_pose = lambda: (None, None)
            n.control_step()
            self.assertEqual(len(calls), 1)
        finally:
            close_node(n)


class LauncherSignals(unittest.TestCase):
    def test_sigterm_reaches_the_cleanup_block(self):
        with tempfile.TemporaryDirectory() as d:
            marker = Path(d, 'cleaned')
            code = ('import sys, time\n'
                    'sys.path.insert(0, %r)\n'
                    'import diaglib\n'
                    'diaglib.interrupt_on_signals()\n'
                    'print("ready", flush=True)\n'
                    'try:\n'
                    '    while True:\n'
                    '        time.sleep(.05)\n'
                    'except KeyboardInterrupt:\n'
                    '    pass\n'
                    'finally:\n'
                    '    open(%r, "w").write("ok")\n'
                    'sys.exit(130)\n') % (str(RACE.parent / 'diag'), str(marker))
            proc = subprocess.Popen([sys.executable, '-c', code], stdout=subprocess.PIPE,
                                    text=True)
            self.assertEqual(proc.stdout.readline().strip(), 'ready')
            proc.send_signal(signal.SIGTERM)
            self.assertEqual(proc.wait(timeout=5), 130)
            self.assertTrue(marker.is_file())

    def test_both_localization_launchers_install_the_handler(self):
        for name in ('launch_amcl.py', 'launch_carto_loc.py'):
            text = (RACE / 'localization' / name).read_text()
            tree = ast.parse(text)
            calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
                     and isinstance(n.func, ast.Attribute)
                     and n.func.attr == 'interrupt_on_signals']
            self.assertTrue(calls, name)
            self.assertIn('SignalHandlerOptions.NO', text, name)
            self.assertIn('except KeyboardInterrupt', text, name)


if __name__ == '__main__':
    unittest.main()
