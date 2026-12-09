#!/usr/bin/env python3
"""real-v2 regressions: lap plausibility, speed cap, late status, launcher signals."""
import ast
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import types
import unittest
from unittest.mock import patch

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag'), str(RACE / 'tests'), str(RACE / 'localization')]
import race_node_real as rn
import diaglib
from test_safety import FakePub, circle_path, make_checker

S = types.SimpleNamespace


def node_args(**kw):
    args = dict(mode='unified', no_avoid=False, sim=False, gt_topic=None,
                yes=True, force=False, laps=3, stall_timeout=0., duration=None,
                speed_cap=None, map_name='test_track', threads=2, plan_slowdown=1)
    args.update(kw)
    return S(**args)


def make_node(args, speed_max=1.):
    import rclpy
    cfg = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
    cfg['topics']['cmd_vel'] = '/real_v2_test/cmd_vel'
    cfg['race']['selfcheck']['require_limo_status'] = False
    cfg['race']['modes']['unified']['speed_max'] = speed_max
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


class MappedObstacleGuard(unittest.TestCase):
    def test_stop_on_an_unchecked_nominal_command_and_resume_after_clear(self):
        n = make_node(node_args())
        try:
            pose = (*n.path_xy[0], float(n.path_heading[0]))
            prime_running(n, pose)
            idxs = np.arange(n.n_path)
            point = n.path_xy[[7]]
            t = rn.time.time()
            n.plan = rn.build_snapshot(n.n_path, idxs, np.zeros(n.n_path),
                                       np.full(n.n_path, .35), 1., {'action': 'none'},
                                       t, t, t, [], obs_pts=point, mapped_pts=point)
            n.control_step()
            self.assertEqual(n.last_cmd, (0., 0.))
            self.assertTrue(any(reason.startswith('mapped_obstacle_') for reason in n.stop_reasons))
            prime_running(n, pose)
            n.control_step()
            self.assertGreater(n.last_cmd[0], 0.)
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
    def test_subscribes_and_logs_when_status_is_available_at_startup(self):
        import rclpy
        self.addCleanup(rclpy.try_shutdown)
        topic_type = 'limo_msgs/msg/LimoStatus'
        with patch.object(rn.RaceNodeReal, 'get_topic_names_and_types',
                          return_value=[('/limo_status', [topic_type])]), \
                patch.object(rn.RaceNodeReal, 'message_type_for', return_value=rn.String):
            n = make_node(node_args())
        try:
            self.assertEqual(n.status_type, topic_type)
            self.assertIn({'t': 0.0, 'msg': 'subscribed to /limo_status (%s)' % topic_type},
                          n.events)
        finally:
            close_node(n)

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


class DriverOverlay(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        self.docs = root / 'Documents'
        checkout = self.docs / 'limo-roboracer-final'
        self.overlay = checkout / 'real/race/tools/overlay.sh'
        self.run_robot = checkout / 'docker/run_robot.sh'
        for original, fixture in ((RACE / 'tools' / 'overlay.sh', self.overlay),
                                  (RACE.parents[1] / 'docker' / 'run_robot.sh', self.run_robot)):
            fixture.parent.mkdir(parents=True)
            shutil.copyfile(original, fixture)
        self.env = dict(os.environ, HOME=str(root), LIMO_DOCUMENTS=str(self.docs),
                        WORKDIR_HOST=str(self.docs))
        for name in ('LIMO_DRIVER_WS', 'OVERLAY_FUNCTIONS_ONLY', 'OV_TEST'):
            self.env.pop(name, None)

    def source(self, **overrides):
        return subprocess.run(
            ['bash', '-c', 'source "$1" "$2"; result=$?; echo "WS=${LIMO_DRIVER_WS:-}"; '
             'echo "OV=${OV_TEST:-}"; exit "$result"', '_', str(self.overlay), str(self.docs)],
            env=dict(self.env, **overrides), capture_output=True, text=True, timeout=10)

    def make_ws(self, name):
        ws = self.docs / name
        install = ws / 'install'
        install.mkdir(parents=True)
        (install / 'setup.bash').write_text('export OV_TEST=%s\n' % name)
        return ws

    def test_limo_basic_ws_is_preferred_then_limo_ws(self):
        ws2 = self.make_ws('limo_ws')
        res = self.source()
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn('WS=%s' % ws2, res.stdout)
        self.assertIn('OV=limo_ws', res.stdout)
        ws1 = self.make_ws('limo_basic_ws')
        res = self.source()
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn('WS=%s' % ws1, res.stdout)
        self.assertIn('OV=limo_basic_ws', res.stdout)

    def test_missing_workspaces_list_candidates_and_fail(self):
        other = self.make_ws('other_ws')
        res = self.source()
        self.assertEqual(res.returncode, 1)
        self.assertEqual(res.stdout.strip().splitlines()[-2:], ['WS=', 'OV='])
        self.assertIn('candidates under', res.stderr)
        self.assertIn(str(other / 'install' / 'setup.bash'), res.stderr)
        res = self.source(LIMO_DRIVER_WS=str(other))
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn('OV=other_ws', res.stdout)

    def test_the_model_decides_which_workspace_wins(self):
        self.make_ws('limo_basic_ws')
        wego = self.make_ws('wego_ws')
        res = self.source(LIMO_MODEL='PRO')
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn('WS=%s' % wego, res.stdout)
        res = self.source(LIMO_MODEL='LIMO1')
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn('OV=limo_basic_ws', res.stdout)

    def test_sourcing_the_same_shell_twice_sources_the_workspace_once(self):
        ws = self.docs / 'limo_basic_ws'
        (ws / 'install').mkdir(parents=True)
        (ws / 'install' / 'setup.bash').write_text('export OV_TEST="${OV_TEST:-}x"\n')
        res = subprocess.run(
            ['bash', '-c', 'source "$1" "$2"; source "$1" "$2"; echo "OV=${OV_TEST:-}"',
             '_', str(self.overlay), str(self.docs)],
            env=dict(self.env, LIMO_MODEL='LIMO1'), capture_output=True, text=True, timeout=10)
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn('OV=x', res.stdout)
        self.assertIn('already sourced', res.stdout)

    def test_run_robot_passes_the_found_workspace_into_the_container(self):
        ws = self.make_ws('limo_ws')
        fake = self.docs.parent / 'bin'
        fake.mkdir()
        (fake / 'docker').write_text('#!/usr/bin/env bash\nif [ "$1" = run ]; then printf "%s\\n" "$@"; fi\n')
        (fake / 'docker').chmod(0o755)
        env = dict(self.env, PATH='%s:%s' % (fake, self.env['PATH']))
        cmd = ['bash', str(self.run_robot), '--model', 'PRO']
        res = subprocess.run(cmd, env=env, stdin=subprocess.DEVNULL,
                             capture_output=True, text=True, timeout=10)
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn('driver workspace: %s' % ws, res.stdout)
        self.assertIn('LIMO_DRIVER_WS=%s' % ws, res.stdout.splitlines())
        self.assertIn('LIMO_DOCUMENTS=%s' % self.docs, res.stdout.splitlines())
        shutil.rmtree(ws)
        res = subprocess.run(cmd, env=env, stdin=subprocess.DEVNULL,
                             capture_output=True, text=True, timeout=10)
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn('no driver workspace found', res.stderr)
        self.assertIn('LIMO_DRIVER_WS=', res.stdout.splitlines())


class ProContainer(unittest.TestCase):
    def test_uses_the_local_image_with_the_robot_account_and_ros_transport(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            setup = home / 'wego_ws/install/setup.bash'
            setup.parent.mkdir(parents=True)
            setup.write_text('export ROS_DOMAIN_ID=19 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp\n')
            sudo = home / 'sudo'
            sudo.write_text('#!/usr/bin/env bash\n'
                            'if [[ "$*" == "docker image inspect $TEST_IMAGE" ]]; then exit 0; fi\n'
                            'if [[ "$*" == "docker image inspect "* ]]; then exit 1; fi\n'
                            'printf "%s\\n" "$@"\n')
            sudo.chmod(0o755)
            for local in ('limo-race-pro:humble', 'wj7777/limo_race:real-v3.6', ''):
                with self.subTest(image=local):
                    env = dict(os.environ, HOME=str(home), PATH=f'{home}:{os.environ["PATH"]}',
                               TEST_IMAGE=local)
                    env.pop('LIMO_PRO_IMAGE', None)
                    res = subprocess.run(['bash', str(RACE.parents[1] / 'docker/pro.sh'), 'true'],
                                         env=env, capture_output=True, text=True, timeout=10)
                    if not local:
                        self.assertEqual(res.returncode, 1, res.stdout + res.stderr)
                        self.assertNotIn('run', res.stdout)
                        self.assertIn('RUNBOOK.md', res.stderr)
                        continue
                    self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
                    passed = res.stdout.splitlines()
                    self.assertIn(local, passed)
                    self.assertIn('--pull=never', passed)
                    self.assertNotIn('--name', passed)
                    self.assertEqual(passed[passed.index('--ipc') + 1], 'host')
                    self.assertEqual(passed[passed.index('--network') + 1], 'host')
                    self.assertIn(f'{os.getuid()}:{os.getgid()}', passed)
                    self.assertIn('ROS_LOCALHOST_ONLY=1', passed)
                    self.assertIn('ROS_DOMAIN_ID=19', passed)
                    self.assertIn('RMW_IMPLEMENTATION=rmw_fastrtps_cpp', passed)
                    self.assertIn('source "$HOME/wego_ws/install/setup.bash"', res.stdout)


class ManualModeConfirmed(unittest.TestCase):
    def cfg(self, require=True):
        return {'race': {'selfcheck': {'require_limo_status': require, 'battery_min_v': 10.}},
                'limo_status': {'ackermann_motion_mode': 1}}

    def test_missing_status_holds_unless_the_flag_is_given(self):
        self.assertEqual(rn.vehicle_status_issues(None, None, 5., self.cfg()),
                         ['vehicle_status_missing'])
        self.assertEqual(rn.vehicle_status_issues(None, None, 5., self.cfg(), manual_mode=True), [])
        self.assertEqual(rn.vehicle_status_issues(None, None, 5., self.cfg(False)), [])

    def test_only_the_motion_mode_check_is_skipped(self):
        st = S(motion_mode=0, error_code=0, battery_voltage=9.)
        plain = rn.vehicle_status_issues(st, 3., 5., self.cfg())
        self.assertEqual(plain, ['vehicle_status_stale', 'wrong_motion_mode', 'battery_untrusted'])
        manual = rn.vehicle_status_issues(st, 3., 5., self.cfg(), manual_mode=True)
        self.assertEqual(manual, ['vehicle_status_stale', 'battery_untrusted'])
        st = S(motion_mode=0, error_code=3, battery_voltage=12.)
        self.assertEqual(rn.vehicle_status_issues(st, 4.5, 5., self.cfg(), manual_mode=True),
                         ['vehicle_error'])

    def test_selfcheck_warns_instead_of_failing_and_keeps_the_other_checks(self):
        for manual in (False, True):
            n = make_node(node_args(manual_mode_confirmed=manual))
            try:
                n.sck['require_limo_status'] = True
                fails, notes = n.selfcheck()
                status_fail = [f for f in fails if 'cannot confirm Ackermann' in f]
                self.assertTrue(any('no /scan' in f for f in fails))
                self.assertTrue(any('localization is not running' in f for f in fails))
                if manual:
                    self.assertEqual(status_fail, [])
                    self.assertTrue(any(x.startswith('WARNING') and 'manual-mode-confirmed' in x
                                        for x in notes))
                else:
                    self.assertEqual(len(status_fail), 1)
                    self.assertFalse(any(x.startswith('WARNING') for x in notes))
                n.status = S(motion_mode=2, error_code=0, battery_voltage=12.)
                fails, notes = n.selfcheck()
                mode_fail = [f for f in fails if f.startswith('motion_mode=')]
                self.assertEqual(len(mode_fail), 0 if manual else 1)
                n.status = S(motion_mode=2, error_code=0, battery_voltage=9.)
                fails, notes = n.selfcheck()
                self.assertTrue(any(f.startswith('battery') for f in fails))
            finally:
                close_node(n)

    def test_cli_knows_the_flag_and_the_report_records_it(self):
        res = subprocess.run([sys.executable, str(RACE / 'race_node_real.py'), '--help'],
                             capture_output=True, text=True)
        self.assertIn('--manual-mode-confirmed', res.stdout)
        src = (RACE / 'race_node_real.py').read_text()
        self.assertIn("'manual_mode_confirmed': bool(getattr(args, 'manual_mode_confirmed', False))", src)
        self.assertIn("started with `--manual-mode-confirmed`", src)


class RemoteGoAndState(unittest.TestCase):
    def test_go_topic_arms_only_an_initialized_idle_node_and_estop_disarms_it(self):
        n = make_node(node_args(yes=False))
        try:
            n.initialized = False
            n.on_go(S(data=True))
            self.assertFalse(n.started)
            n.initialized = True
            n.on_go(S(data=False))
            self.assertFalse(n.started)
            self.assertTrue(n.on_go(S(data=True)) is None and n.started)
            self.assertTrue(any(m == 'GO from /race/go' for m in (e['msg'] for e in n.events)))
            n.on_estop(S(data=True))
            self.assertTrue(n.estop)
            self.assertFalse(n.started)
            self.assertEqual(n.cmd_pub.sent[-1],
                             (rn.diaglib.STOP_SPEED_MPS, 0.))
            n.on_go(S(data=True))
            self.assertFalse(n.started)
            n.on_estop(S(data=False))
            self.assertFalse(n.estop)
            self.assertFalse(n.started)
            n.on_go(S(data=True))
            self.assertFalse(n.started)
            self.assertTrue(any('출발 거부' in m for m in (e['msg'] for e in n.events)))
            n.pose = (0., 0., 0.)
            n.scan_usable = True
            n.verified_reseed_pose = lambda pose, prefer_refine=False: (pose, 'test match', .05)
            n.reseed_pose = lambda pose: None
            n.on_go(S(data=True))
            self.assertTrue(n.started)
            n.kb.lines = ['e']
            n.handle_keys()
            self.assertTrue(n.estop and not n.started)
            n.kb.lines = ['e', 'go']
            n.handle_keys()
            self.assertFalse(n.estop)
            self.assertTrue(n.started)
        finally:
            close_node(n)

    def test_state_line_is_published_at_most_twice_a_second(self):
        n = make_node(node_args(yes=False))
        try:
            sent = []
            n.state_pub = S(publish=lambda m: sent.append(m.data))
            n.publish_state(100.)
            n.publish_state(100.2)
            n.publish_state(100.6)
            self.assertEqual(len(sent), 2)
            self.assertIn('state=wait started=0 estop=0', sent[0])
            self.assertIn('cmd=0.00,0.00', sent[0])
        finally:
            close_node(n)

class KillSwitchToggle(unittest.TestCase):
    def test_demonstration_sequence_toggle_on_stops_off_does_not_restart(self):
        n = make_node(node_args(yes=False))
        try:
            n.initialized = True
            n.on_go(S(data=True))
            n.publish_cmd(.5, .1)
            self.assertEqual(n.last_cmd, (.5, .05))
            n.on_estop(S(data=True))
            self.assertEqual(n.cmd_pub.sent[-1],
                             (rn.diaglib.STOP_SPEED_MPS, 0.))
            self.assertTrue(n.estop and not n.started)
            n.on_estop(S(data=True))
            self.assertTrue(n.estop and not n.started)
            n.publish_cmd(.5, .1)
            self.assertEqual(n.last_cmd, (0., 0.))
            n.on_estop(S(data=False))
            self.assertFalse(n.estop)
            self.assertFalse(n.started)
            n.publish_cmd(.5, .1)
            self.assertEqual(n.last_cmd, (0., 0.))
            n.on_estop(S(data=False))
            self.assertFalse(n.started)
            n.pose = (0., 0., 0.)
            n.scan_usable = True
            n.verified_reseed_pose = lambda pose, prefer_refine=False: (pose, 'test match', .05)
            n.reseed_pose = lambda pose: None
            n.on_go(S(data=True))
            self.assertTrue(n.started)
            n.publish_cmd(.5, .1)
            self.assertEqual(n.last_cmd, (.5, .05))
            n.kb.lines = ['e']
            n.handle_keys()
            self.assertTrue(n.estop)
            n.kb.lines = ['e']
            n.handle_keys()
            self.assertFalse(n.estop)
            self.assertFalse(n.started)
            engaged = [e['msg'] for e in n.events if 'ENGAGED' in e['msg']]
            released = [e['msg'] for e in n.events if 'released' in e['msg']]
            self.assertEqual(len(engaged), 2)
            self.assertEqual(len(released), 2)
        finally:
            close_node(n)


class InitialPoseTool(unittest.TestCase):
    TOOL = RACE / 'tools' / 'set_initialpose.py'

    def test_amcl_cleanup_finishes_all_children_after_repeated_stop_signals(self):
        import launch_amcl as la
        signals = (signal.SIGINT, signal.SIGTERM)
        previous = {sig: signal.getsignal(sig) for sig in signals}

        def stop_child(_):
            for sig in signals:
                self.assertEqual(signal.getsignal(sig), signal.SIG_IGN)
                signal.raise_signal(sig)

        with patch.object(la, 'stop', side_effect=stop_child) as stop, \
                patch.object(la.rclpy, 'ok', return_value=False):
            la.stop_localization(['map server', 'amcl', 'lifecycle'])
        self.assertEqual([call.args[0] for call in stop.call_args_list],
                         ['lifecycle', 'amcl', 'map server'])
        self.assertEqual({sig: signal.getsignal(sig) for sig in signals}, previous)

    def run_tool(self, *args, timeout=40):
        env = dict(os.environ, ROS_DOMAIN_ID='219', ROS_LOCALHOST_ONLY='1')
        with tempfile.TemporaryDirectory() as d:
            return subprocess.run([sys.executable, str(self.TOOL), '--model', 'PRO', '--config',
                                   str(RACE.parent / 'config' / 'robot.yaml'), '--logdir', d,
                                   *args], env=env, capture_output=True, text=True, timeout=timeout)

    def test_refuses_the_map_origin_and_reports_a_missing_amcl(self):
        res = self.run_tool('--map-name', 'no_such_map', '--wait', '1')
        self.assertEqual(res.returncode, 2, res.stdout + res.stderr)
        self.assertIn('refusing to seed the map origin', res.stdout)
        res = self.run_tool('--map-name', 'no_such_map', '--pose', '1,2,0.5', '--wait', '1')
        self.assertEqual(res.returncode, 1, res.stdout + res.stderr)
        self.assertIn('nobody subscribes to /initialpose', res.stdout)

    def test_seeds_a_fake_amcl_and_reads_back_the_pose(self):
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from std_srvs.srv import Empty
        import launch_amcl as la
        os.environ.setdefault('ROS_DOMAIN_ID', '219')
        rclpy.init()
        fake = Node('fake_amcl_for_test')
        got = []
        pub = fake.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', la.LATCHED)
        calls = []

        def on_init(msg):
            got.append(msg)
            out = PoseWithCovarianceStamped()
            out.header.frame_id = 'map'
            out.header.stamp = fake.get_clock().now().to_msg()
            out.pose.pose.position.x = msg.pose.pose.position.x + 0.1
            out.pose.pose.position.y = msg.pose.pose.position.y
            out.pose.pose.orientation = msg.pose.pose.orientation
            c = [0.] * 36
            c[0] = c[7] = 0.02
            c[35] = 0.01
            out.pose.covariance = c
            pub.publish(out)

        def on_nomotion(req, resp):
            calls.append(1)
            return resp

        fake.create_subscription(PoseWithCovarianceStamped, '/initialpose', on_init, la.LATCHED)
        fake.create_service(Empty, '/request_nomotion_update', on_nomotion)
        import threading
        stop = threading.Event()

        def spin():
            while not stop.is_set():
                rclpy.spin_once(fake, timeout_sec=0.1)
        th = threading.Thread(target=spin, daemon=True)
        th.start()
        try:
            res = self.run_tool('--map-name', 'no_such_map', '--pose', '1,2,0.5', '--wait', '6',
                                '--nomotion', '2')
        finally:
            stop.set()
            th.join(2.)
            fake.destroy_node()
            rclpy.shutdown()
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertEqual(len(got), 1)
        self.assertAlmostEqual(got[0].pose.pose.position.x, 1.)
        self.assertAlmostEqual(got[0].pose.covariance[0], .05)
        self.assertIn('0.100 m from the seed', res.stdout)
        self.assertIn('PASS', res.stdout)
        self.assertEqual(len(calls), 2)


if __name__ == '__main__':
    unittest.main()
