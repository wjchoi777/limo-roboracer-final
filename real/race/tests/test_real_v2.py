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
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag'), str(RACE / 'tests'), str(RACE / 'localization')]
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


class RobotLogsPush(unittest.TestCase):
    SCRIPT = RACE / 'tools' / 'push_robot_logs.sh'

    def git(self, cwd, *args):
        return subprocess.run(['git', '-c', 'user.name=t', '-c', 'user.email=t@t', *args], cwd=cwd,
                              check=True, capture_output=True, text=True).stdout

    def make_repo(self, root):
        remote = Path(root, 'remote.git')
        self.git(root, 'init', '-q', '--bare', str(remote))
        work = Path(root, 'work')
        self.git(root, 'clone', '-q', str(remote), str(work))
        tools = work / 'real' / 'race' / 'tools'
        tools.mkdir(parents=True)
        (tools / 'push_robot_logs.sh').write_bytes(self.SCRIPT.read_bytes())
        (tools / 'push_robot_logs.sh').chmod(0o755)
        (work / '.gitignore').write_text('logs/**/*.csv\nlogs/bags/\n*.db3\nreal/race/maps/\n')
        self.git(work, 'add', '-A')
        self.git(work, 'commit', '-q', '-m', 'code')
        self.git(work, 'push', '-q', 'origin', 'HEAD:refs/heads/main')
        run = work / 'logs' / 'PRO_robot_20261119_100000'
        run.mkdir(parents=True)
        (run / 'race_raw.csv').write_text('t,v\n0,0\n')
        (run / 'race_node_real.json').write_text('{}')
        bag = run / 'insurance_bag'
        bag.mkdir()
        (bag / 'data.db3').write_bytes(b'\0' * 64)
        maps = work / 'real' / 'race' / 'maps' / 'track_real'
        maps.mkdir(parents=True)
        (maps / 'map.yaml').write_text('image: map.pgm\n')
        (maps / 'global_path.npz').write_bytes(b'npz')
        return remote, work

    def run_script(self, work, *args, env=None):
        full = dict(os.environ, GIT_TERMINAL_PROMPT='0', **(env or {}))
        return subprocess.run(['bash', str(work / 'real/race/tools/push_robot_logs.sh'), *args],
                              cwd=work, capture_output=True, text=True, env=full)

    def test_logs_and_map_land_on_the_logs_branch_without_bags_or_code_changes(self):
        with tempfile.TemporaryDirectory() as root:
            remote, work = self.make_repo(root)
            head = self.git(work, 'rev-parse', 'HEAD').strip()
            dry = self.run_script(work, '--map', 'track_real', '--dry-run')
            self.assertEqual(dry.returncode, 0, dry.stderr)
            self.assertNotIn('robot-logs', self.git(root, '--git-dir', str(remote), 'branch'))
            res = self.run_script(work, '--map', 'track_real')
            self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
            files = self.git(root, '--git-dir', str(remote), 'ls-tree', '-r', '--name-only',
                             'robot-logs').splitlines()
            self.assertTrue(any(f.endswith('PRO_robot_20261119_100000/race_raw.csv') for f in files), files)
            self.assertTrue(any(f.endswith('PRO_robot_20261119_100000/race_node_real.json') for f in files))
            self.assertTrue(any(f.endswith('maps/track_real/map.yaml') for f in files))
            self.assertTrue(any('/MANIFEST_' in f for f in files))
            self.assertFalse(any(f.endswith('.db3') for f in files), files)
            self.assertFalse(any(f.endswith('push_robot_logs.sh') for f in files), files)
            manifest = [f for f in files if '/MANIFEST_' in f][0]
            text = self.git(root, '--git-dir', str(remote), 'show', 'robot-logs:' + manifest)
            self.assertIn('source_commit=' + head, text)
            self.assertEqual(self.git(work, 'rev-parse', 'HEAD').strip(), head)
            self.assertEqual(self.git(work, 'rev-parse', '--abbrev-ref', 'HEAD').strip(), 'master'
                             if 'master' in self.git(work, 'branch') else 'main')
            self.assertEqual(self.git(work, 'worktree', 'list').count('\n'), 1)
            again = self.run_script(work)
            self.assertEqual(again.returncode, 0, again.stderr)
            self.assertIn('nothing new', again.stdout)
            (work / 'logs' / 'PRO_robot_20261119_110000').mkdir()
            (work / 'logs' / 'PRO_robot_20261119_110000' / 'race_node_real.md').write_text('# run')
            third = self.run_script(work, '--no-push')
            self.assertEqual(third.returncode, 0, third.stderr)
            self.assertIn('push skipped', third.stdout)
            local = self.git(work, 'ls-tree', '-r', '--name-only', 'robot-logs')
            self.assertIn('PRO_robot_20261119_110000/race_node_real.md', local)

    def test_a_failed_push_is_retried_by_the_next_run_and_history_is_kept(self):
        with tempfile.TemporaryDirectory() as root:
            remote, work = self.make_repo(root)
            self.git(work, 'remote', 'set-url', 'origin', str(Path(root, 'absent.git')))
            first = self.run_script(work, '--message', 'first')
            self.assertEqual(first.returncode, 1, first.stdout + first.stderr)
            self.assertIn('kept on local branch', first.stderr)
            self.git(work, 'remote', 'set-url', 'origin', str(remote))
            second = self.run_script(work, '--message', 'unused')
            self.assertEqual(second.returncode, 0, second.stdout + second.stderr)
            self.assertIn('nothing new', second.stdout)
            self.assertIn('pushed robot-logs', second.stdout)
            log = self.git(root, '--git-dir', str(remote), 'log', '--format=%s', 'robot-logs').split()
            self.assertEqual(log, ['first'])
            (work / 'logs' / 'PRO_robot_20261119_120000').mkdir()
            (work / 'logs' / 'PRO_robot_20261119_120000' / 'race_node_real.json').write_text('{}')
            third = self.run_script(work, '--message', 'second')
            self.assertEqual(third.returncode, 0, third.stdout + third.stderr)
            log = self.git(root, '--git-dir', str(remote), 'log', '--format=%s', 'robot-logs').split()
            self.assertEqual(log, ['second', 'first'])
            files = self.git(root, '--git-dir', str(remote), 'ls-tree', '-r', '--name-only',
                             'robot-logs')
            self.assertIn('PRO_robot_20261119_100000/race_raw.csv', files)
            self.assertIn('PRO_robot_20261119_120000/race_node_real.json', files)
            fourth = self.run_script(work)
            self.assertEqual(fourth.returncode, 0, fourth.stderr)
            self.assertIn('already at', fourth.stdout)

    def test_nothing_to_push_is_an_error_and_a_missing_map_is_refused(self):
        with tempfile.TemporaryDirectory() as root:
            remote, work = self.make_repo(root)
            res = self.run_script(work, '--logs', 'logs/NOPE_*', '--no-push')
            self.assertEqual(res.returncode, 1)
            res = self.run_script(work, '--map', 'absent', '--no-push')
            self.assertEqual(res.returncode, 1)


class DriverOverlay(unittest.TestCase):
    OVERLAY = RACE / 'tools' / 'overlay.sh'
    RUN_ROBOT = RACE.parents[1] / 'docker' / 'run_robot.sh'

    def source(self, docs, env=None):
        e = dict(os.environ, HOME=str(docs), LIMO_DOCUMENTS=str(docs))
        e.pop('LIMO_DRIVER_WS', None)
        e.update(env or {})
        return subprocess.run(['bash', '-c', 'source "$1" "$2"; echo "WS=${LIMO_DRIVER_WS:-}"; '
                               'echo "OV=${OV_TEST:-}"', '_', str(self.OVERLAY), str(docs)],
                              env=e, capture_output=True, text=True)

    def make_ws(self, docs, name):
        d = Path(docs, name, 'install')
        d.mkdir(parents=True)
        (d / 'setup.bash').write_text('export OV_TEST=%s\n' % name)
        return Path(docs, name)

    def test_limo_basic_ws_is_preferred_then_limo_ws(self):
        with tempfile.TemporaryDirectory() as docs:
            ws2 = self.make_ws(docs, 'limo_ws')
            res = self.source(docs)
            self.assertEqual(res.returncode, 0, res.stderr)
            self.assertIn('WS=%s' % ws2, res.stdout)
            self.assertIn('OV=limo_ws', res.stdout)
            ws1 = self.make_ws(docs, 'limo_basic_ws')
            res = self.source(docs)
            self.assertIn('WS=%s' % ws1, res.stdout)
            self.assertIn('OV=limo_basic_ws', res.stdout)

    def test_missing_workspaces_list_candidates_and_fail(self):
        with tempfile.TemporaryDirectory() as docs:
            other = self.make_ws(docs, 'other_ws')
            res = self.source(docs)
            self.assertEqual(res.stdout.strip().splitlines()[-2:], ['WS=', 'OV='])
            self.assertIn('candidates under', res.stderr)
            self.assertIn(str(other / 'install' / 'setup.bash'), res.stderr)
            res = self.source(docs, {'LIMO_DRIVER_WS': str(other)})
            self.assertIn('OV=other_ws', res.stdout)

    def test_run_robot_passes_the_found_workspace_into_the_container(self):
        with tempfile.TemporaryDirectory() as root:
            docs = Path(root, 'Documents')
            ws = self.make_ws(docs, 'limo_ws')
            fake = Path(root, 'bin')
            fake.mkdir()
            (fake / 'docker').write_text('#!/usr/bin/env bash\nif [ "$1" = run ]; then printf "%s\\n" "$@"; fi\n')
            (fake / 'docker').chmod(0o755)
            env = dict(os.environ, PATH='%s:%s' % (fake, os.environ['PATH']),
                       WORKDIR_HOST=str(docs))
            res = subprocess.run(['bash', str(self.RUN_ROBOT), '--model', 'PRO'], env=env,
                                 stdin=subprocess.DEVNULL, capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)
            self.assertIn('driver workspace: %s' % ws, res.stdout)
            self.assertIn('LIMO_DRIVER_WS=%s' % ws, res.stdout.splitlines())
            self.assertIn('LIMO_DOCUMENTS=%s' % docs, res.stdout.splitlines())
            subprocess.run(['rm', '-rf', str(ws)], check=True)
            res = subprocess.run(['bash', str(self.RUN_ROBOT), '--model', 'PRO'], env=env,
                                 stdin=subprocess.DEVNULL, capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)
            self.assertIn('no driver workspace found', res.stderr)
            self.assertIn('LIMO_DRIVER_WS=', res.stdout.splitlines())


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

    def test_racectl_knows_the_commands(self):
        res = subprocess.run([sys.executable, str(RACE / 'tools' / 'racectl.py'), '--help'],
                             capture_output=True, text=True)
        for word in ('go', 'estop', 'release', 'status'):
            self.assertIn(word, res.stdout)
        src = (RACE / 'tools' / 'racectl.py').read_text()
        self.assertIn("'/race/go', True", src)
        self.assertIn("'/race/estop', True", src)
        self.assertIn("'/race/estop', False", src)


class DetachedSession(unittest.TestCase):
    SCRIPT = RACE / 'tools' / 'session.sh'

    def run_sh(self, sdir, *args, backend='setsid'):
        env = dict(os.environ, SESSION_DIR=sdir, SESSION_SOURCE='/dev/null', SESSION_BACKEND=backend)
        return subprocess.run(['bash', str(self.SCRIPT), *args], env=env, capture_output=True,
                              text=True, timeout=60)

    def test_node_survives_a_killed_launcher_shell_and_stops_on_sigint(self):
        with tempfile.TemporaryDirectory() as sdir:
            env = dict(os.environ, SESSION_DIR=sdir, SESSION_SOURCE='/dev/null', SESSION_BACKEND='setsid')
            launcher = subprocess.Popen(
                ['bash', '-c', 'bash "$0" start t -- bash -c \'trap "echo got-int; exit 0" INT; '
                 'while true; do echo tick; sleep 0.2; done\' && sleep 30', str(self.SCRIPT)],
                env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            pidf = Path(sdir, 't.pid')
            for _ in range(100):
                if pidf.is_file() and pidf.read_text().strip():
                    break
                time.sleep(.1)
            pid = int(pidf.read_text())
            launcher.kill()
            launcher.wait(timeout=5)
            time.sleep(1.)
            os.kill(pid, 0)
            res = self.run_sh(sdir, 'status', 't')
            self.assertIn('t: RUNNING pid %d' % pid, res.stdout)
            n_before = Path(sdir, 't.log').read_text().count('tick')
            time.sleep(.6)
            self.assertGreater(Path(sdir, 't.log').read_text().count('tick'), n_before)
            res = self.run_sh(sdir, 'stop', 't')
            self.assertIn('t: stopped', res.stdout)
            self.assertNotIn('kill -TERM', res.stdout)
            self.assertIn('got-int', Path(sdir, 't.log').read_text())
            with self.assertRaises(ProcessLookupError):
                os.kill(pid, 0)

    def test_start_refuses_a_duplicate_and_reports_a_dead_command(self):
        with tempfile.TemporaryDirectory() as sdir:
            res = self.run_sh(sdir, 'start', 'x', '--', 'sleep', '30')
            self.assertEqual(res.returncode, 0, res.stderr)
            res = self.run_sh(sdir, 'start', 'x', '--', 'sleep', '30')
            self.assertEqual(res.returncode, 1)
            self.assertIn('already running', res.stderr)
            self.run_sh(sdir, 'stop', 'x')
            res = self.run_sh(sdir, 'start', 'y', '--', 'false')
            self.assertEqual(res.returncode, 1)
            self.assertIn('did not start', res.stderr)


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

    def run_tool(self, *args, timeout=40):
        env = dict(os.environ, ROS_DOMAIN_ID='219', ROS_LOCALHOST_ONLY='1')
        with tempfile.TemporaryDirectory() as d:
            return subprocess.run([sys.executable, str(self.TOOL), '--model', 'PRO', '--config',
                                   str(RACE.parent / 'config' / 'default_PRO.yaml'), '--logdir', d,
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
