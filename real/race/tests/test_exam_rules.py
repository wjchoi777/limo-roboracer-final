#!/usr/bin/env python3
"""Exam rules: keyboard start, remote-control estop, restart after a heading change."""
import math
from pathlib import Path
import sys
import types
import unittest

import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag')]
import race_node_real as rn

CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())


def status(control_mode=1, motion_mode=1, battery=12.0, error=0):
    return types.SimpleNamespace(control_mode=control_mode, motion_mode=motion_mode,
                                 battery_voltage=battery, error_code=error)


class RemoteEstopIssue(unittest.TestCase):
    def test_remote_on_is_an_input_quality_issue(self):
        issues = rn.vehicle_status_issues(status(control_mode=3), 100.0, 100.0, CFG)
        self.assertIn('remote_control_on', issues)

    def test_remote_off_is_clean(self):
        self.assertEqual(rn.vehicle_status_issues(status(), 100.0, 100.0, CFG), [])

    def test_manual_mode_still_skips_the_driver_modes(self):
        issues = rn.vehicle_status_issues(status(control_mode=3), 100.0, 100.0, CFG,
                                          manual_mode=True)
        self.assertNotIn('remote_control_on', issues)


class Fake:
    remote_blocked = rn.RaceNodeReal.remote_blocked
    restart_pose_fix = rn.RaceNodeReal.restart_pose_fix
    request_go = rn.RaceNodeReal.request_go
    set_estop = rn.RaceNodeReal.set_estop
    handle_keys = rn.RaceNodeReal.handle_keys

    def __init__(self, fix=((1., 2., 0.1), 'refine', 0.05), control_mode=1,
                 initialized=True, sim=False):
        import threading
        self.out_lock = threading.RLock()
        self.cfg = CFG
        self.session = types.SimpleNamespace(sim=sim)
        self.manual_mode = False
        self.status = status(control_mode=control_mode)
        self.pose = (1., 2., 0.0)
        self.scan_usable = True
        self.initialized = initialized
        self.started = False
        self.estop = False
        self.halted = False
        self.finished = False
        self.go_pending = False
        self.match_max = 0.14
        self.restart_fix = 'passed'
        self.restart_fix_t = 0.0
        self.restart_fix_ok = 0
        self.restart_fix_refused = 0
        self.rc_estop_events = 0
        self.kappa_prev = 0.0
        self.lat_i = 0.0
        self.last_ctl = None
        self.logs = []
        self.seeded = []
        self._fix = fix
        self.exit_reason = None
        self.kb = types.SimpleNamespace(take=lambda: list(self.keys))
        self.keys = []

    def log(self, msg):
        self.logs.append(msg)

    def verified_reseed_pose(self, pose, prefer_refine=False):
        return self._fix

    def reseed_pose(self, pose):
        self.seeded.append(tuple(pose))

    def _publish_twist(self, v, omega):
        self.sent = (v, omega)


class RemoteEstopBehaviour(unittest.TestCase):
    def test_go_is_refused_while_the_remote_is_on(self):
        n = Fake(control_mode=3)
        self.assertFalse(n.request_go('keyboard'))
        self.assertFalse(n.started)
        self.assertIn('control_mode=3', n.logs[-1])
        self.assertIn('bringup 재시작 불필요', n.logs[-1])

    def test_go_works_again_once_the_remote_is_off(self):
        n = Fake(control_mode=3)
        n.request_go('keyboard')
        n.status = status(control_mode=1)
        self.assertTrue(n.request_go('keyboard'))
        self.assertTrue(n.started)

    def test_the_simulator_is_not_gated_on_the_driver_mode(self):
        n = Fake(control_mode=3, sim=True)
        self.assertTrue(n.request_go('keyboard'))

    def test_estop_release_asks_for_a_fresh_fix_and_zeroes_output(self):
        n = Fake()
        n.started = True
        n.set_estop(True, source='리모컨')
        self.assertEqual(n.sent, (0.0, 0.0))
        self.assertFalse(n.started)
        self.assertEqual(n.restart_fix, 'passed')
        n.set_estop(False, source='keyboard')
        self.assertEqual(n.restart_fix, 'pending')


class RestartAfterHeadingChange(unittest.TestCase):
    def test_a_passing_match_reseeds_and_lets_go_through(self):
        n = Fake()
        n.restart_fix = 'pending'
        self.assertTrue(n.request_go('keyboard'))
        self.assertEqual(n.seeded, [(1., 2., 0.1)])
        self.assertEqual(n.restart_fix, 'passed')
        self.assertEqual(n.restart_fix_ok, 1)
        self.assertTrue(n.started)
        self.assertTrue(any('재정합 통과' in m for m in n.logs))

    def test_a_failing_match_refuses_the_start_with_one_line(self):
        n = Fake(fix=(None, 'scan matches the map at 0.330 m, over the 0.140 m limit', 0.33))
        n.restart_fix = 'pending'
        self.assertFalse(n.request_go('keyboard'))
        self.assertFalse(n.started)
        self.assertEqual(n.seeded, [])
        self.assertEqual(n.restart_fix, 'failed')
        refusals = [m for m in n.logs if '출발 거부' in m]
        self.assertEqual(len(refusals), 1)
        self.assertIn('0.330 m', refusals[0])

    def test_a_fix_past_the_bound_is_a_refusal_not_a_jump(self):
        n = Fake(fix=(None, 'fix 1.571 rad is past the 0.25 m / 0.20 rad bound', None))
        n.restart_fix = 'pending'
        self.assertFalse(n.request_go('keyboard'))
        self.assertEqual(n.seeded, [])
        self.assertIn('past the', n.logs[-1])

    def test_retrying_go_runs_the_match_again(self):
        n = Fake(fix=(None, 'no usable scan', None))
        n.restart_fix = 'pending'
        self.assertFalse(n.request_go('keyboard'))
        n._fix = ((1., 2., 0.1), 'refine', 0.06)
        self.assertTrue(n.request_go('keyboard'))
        self.assertTrue(n.started)

    def test_a_missing_scan_refuses_without_marking_a_failure(self):
        n = Fake()
        n.restart_fix = 'pending'
        n.scan_usable = False
        self.assertFalse(n.request_go('keyboard'))
        self.assertIn('스캔·자세가 아직 없다', n.logs[-1])
        self.assertEqual(n.restart_fix_refused, 0)

    def test_the_first_start_is_not_gated_on_a_restart_fix(self):
        n = Fake()
        self.assertEqual(n.restart_fix, 'passed')
        self.assertTrue(n.request_go('keyboard'))
        self.assertEqual(n.seeded, [])


class KeyboardStart(unittest.TestCase):
    def test_only_go_starts_the_car(self):
        for key in ('', ' ', 'x', 'enter', 'GO', 'gogo', 'y', 'yes', '1', 'go ', 'start!'):
            n = Fake()
            n.keys = [key]
            n.handle_keys()
            self.assertFalse(n.started, 'key %r started the car' % key)

    def test_the_three_start_words_work(self):
        for key in ('go', 'g', 'start'):
            n = Fake()
            n.keys = [key]
            n.handle_keys()
            self.assertTrue(n.started, 'key %r did not start' % key)

    def test_before_the_start_gate_go_only_latches(self):
        n = Fake(initialized=False)
        n.keys = ['go']
        n.handle_keys()
        self.assertFalse(n.started)
        self.assertTrue(n.go_pending)

    def test_a_latched_go_is_dropped_by_an_estop(self):
        n = Fake(initialized=False)
        n.request_go('keyboard')
        self.assertTrue(n.go_pending)
        n.estop = True
        n.initialized = True
        n.keys = ['go']
        n.handle_keys()
        self.assertFalse(n.started)


class ExamDayRunbook(unittest.TestCase):
    text = (RACE.parents[1] / 'RUNBOOK.md').read_text()

    def section(self):
        return self.text[self.text.index('## 0. 시험 당일 순서'):self.text.index('## 1. ')]

    def test_the_day_order_is_in_one_section(self):
        body = self.section()
        order = ['git clone', 'docker pull', 'maps/exam', '와이파이 끄기',
                 'bringup.launch.py', 'docker run', 'dds_check.py',
                 'precompute_real.py --map-name exam --rviz-start',
                 'race.launch.py map_name:=exam']
        at = -1
        for needle in order:
            found = body.find(needle, at + 1)
            self.assertGreater(found, at, 'out of order or missing: %r' % needle)
            at = found

    def test_the_container_step_is_the_loopback_command(self):
        body = self.section()
        command = [line for line in body.splitlines() if 'docker run' in line][0]
        self.assertIn('wj7777/limo_race:real-v3.6', command)
        self.assertIn('CYCLONEDDS_URI=file://', command)
        self.assertNotIn('--ipc host', command)

    def test_the_check_runs_with_the_wifi_already_off(self):
        body = self.section()
        self.assertLess(body.index('와이파이 끄기'), body.index('dds_check.py'))
        self.assertIn('와이파이가 꺼진 상태에서 통신을 먼저 확인한다', body)

    def test_the_three_exam_rules_are_stated(self):
        body = self.section()
        for needle in ('go` 를 치고 Enter', '리모컨 비상정지', 'clear` → `go',
                       '0.14 m 이하', 'map.yaml'):
            self.assertTrue(needle in body, 'the day order is missing %r' % needle)


if __name__ == '__main__':
    unittest.main()
