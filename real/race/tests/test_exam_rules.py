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

CONFIGS = {'PRO': yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text()),
           'LIMO1': yaml.safe_load((RACE.parent / 'config/default_LIMO1.yaml').read_text())}
CFG = CONFIGS['PRO']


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
    remote_estop_if_needed = rn.RaceNodeReal.remote_estop_if_needed
    restart_pose_fix = rn.RaceNodeReal.restart_pose_fix
    request_repose = rn.RaceNodeReal.request_repose
    request_go = rn.RaceNodeReal.request_go
    set_estop = rn.RaceNodeReal.set_estop
    handle_keys = rn.RaceNodeReal.handle_keys
    rc_auto_resume = rn.RaceNodeReal.rc_auto_resume

    def __init__(self, fix=((1., 2., 0.1), 'refine', 0.05), control_mode=1,
                 initialized=True, sim=False, cfg=None):
        import threading
        self.out_lock = threading.RLock()
        self.cfg = CFG if cfg is None else cfg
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
        self.repose_ok = 0
        self.repose_refused = 0
        self.repose_why = ''
        self._search = None
        self.rc_estop_events = 0
        self.rc_resume_armed = False
        self.rc_release_t = None
        self.last_status_t = 100.0
        self.v_meas = 0.0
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

    def search_pose_globally(self):
        if self._search is None:
            self.repose_why = 'two places on the track match almost equally'
        return self._search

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


class BothModels(unittest.TestCase):
    def test_the_two_configs_agree_on_what_the_driver_bytes_mean(self):
        pro, one = CONFIGS['PRO']['limo_status'], CONFIGS['LIMO1']['limo_status']
        self.assertEqual(pro['command_control_mode'], one['command_control_mode'])
        self.assertEqual(pro['ackermann_motion_mode'], one['ackermann_motion_mode'])
        self.assertEqual(pro['command_control_mode'], 1)

    def test_only_go_starts_either_car(self):
        for model, cfg in CONFIGS.items():
            for key in ('', ' ', 'x', 'enter', 'GO', 'y', '1', 'start!'):
                n = Fake(cfg=cfg)
                n.keys = [key]
                n.handle_keys()
                self.assertFalse(n.started, '%s: key %r started the car' % (model, key))
            n = Fake(cfg=cfg)
            n.keys = ['go']
            n.handle_keys()
            self.assertTrue(n.started, '%s: go did not start' % model)

    def test_the_remote_stops_either_car_mid_drive_with_the_same_line(self):
        for model, cfg in CONFIGS.items():
            n = Fake(cfg=cfg, control_mode=3)
            n.started = True
            quality = rn.vehicle_status_issues(status(control_mode=3), 100.0, 100.0, cfg)
            self.assertIn('remote_control_on', quality, model)
            self.assertTrue(n.remote_estop_if_needed(quality), model)
            self.assertTrue(n.estop, model)
            self.assertFalse(n.started, model)
            self.assertEqual(n.sent, (0.0, 0.0), model)
            self.assertEqual(n.rc_estop_events, 1, model)
            self.assertTrue(any('리모컨 비상정지' in m for m in n.logs), model)
            self.assertFalse(n.remote_estop_if_needed(quality), model)
            self.assertEqual(n.rc_estop_events, 1, model)

    def test_turning_the_remote_off_then_clear_and_go_restarts_either_car(self):
        for model, cfg in CONFIGS.items():
            n = Fake(cfg=cfg, control_mode=3)
            n.started = True
            n.remote_estop_if_needed(rn.vehicle_status_issues(
                status(control_mode=3), 100.0, 100.0, cfg))
            self.assertFalse(n.request_go('keyboard'), model)
            n.status = status(control_mode=1)
            n.set_estop(False, source='keyboard')
            self.assertEqual(n.restart_fix, 'pending', model)
            self.assertTrue(n.request_go('keyboard'), model)
            self.assertEqual(n.seeded, [(1., 2., 0.1)], model)
            self.assertTrue(n.started, model)

    def test_a_heading_change_that_cannot_be_matched_refuses_on_either_car(self):
        for model, cfg in CONFIGS.items():
            n = Fake(cfg=cfg,
                     fix=(None, 'scan matches the map at 0.330 m, over the 0.140 m limit', 0.33))
            n.restart_fix = 'pending'
            self.assertFalse(n.request_go('keyboard'), model)
            self.assertEqual(n.seeded, [], model)
            self.assertEqual(len([m for m in n.logs if '출발 거부' in m]), 1, model)

    def test_the_match_limit_and_the_fix_bounds_are_the_same_on_both(self):
        for key, want in (('match_max_m', 0.14),):
            self.assertEqual(float(CONFIGS['PRO']['race']['selfcheck'][key]), want)
            self.assertEqual(float(CONFIGS['LIMO1']['race']['selfcheck'][key]), want)
        for model, cfg in CONFIGS.items():
            restart = cfg['race']['localization']['reseed']
            self.assertEqual(float(restart['max_fix_m']), 0.25, model)
            self.assertEqual(float(restart['max_fix_rad']), 0.20, model)


class Repose(unittest.TestCase):
    def test_pose_re_matches_the_standing_car_and_seeds_it(self):
        n = Fake()
        self.assertTrue(n.request_repose('keyboard'))
        self.assertEqual(n.seeded, [(1., 2., 0.1)])
        self.assertEqual(n.restart_fix, 'passed')
        self.assertEqual(n.repose_ok, 1)

    def test_pose_falls_back_to_a_whole_path_laser_search(self):
        n = Fake(fix=(None, 'scan matches the map at 0.330 m, over the 0.140 m limit', 0.33))
        n._search = ((7.0, 1.2, 1.9), 200, 0.052, 0.067)
        self.assertTrue(n.request_repose('keyboard'))
        self.assertEqual(n.seeded, [(7.0, 1.2, 1.9)])
        self.assertEqual(n.restart_fix, 'pending')
        self.assertTrue(any('경로 200 번' in m for m in n.logs))

    def test_an_ambiguous_place_is_refused_and_says_what_to_do(self):
        n = Fake(fix=(None, 'scan matches the map at 0.330 m, over the 0.140 m limit', 0.33))
        self.assertFalse(n.request_repose('keyboard'))
        self.assertEqual(n.seeded, [])
        self.assertEqual(n.repose_refused, 1)
        self.assertIn('코너', n.logs[-1])

    def test_pose_is_refused_while_the_car_is_driving(self):
        n = Fake()
        n.started = True
        self.assertFalse(n.request_repose('/race/repose'))
        self.assertEqual(n.seeded, [])
        self.assertIn('주행 중', n.logs[-1])

    def test_pose_is_accepted_again_once_the_car_is_stopped(self):
        n = Fake()
        n.started = True
        n.estop = True
        self.assertTrue(n.request_repose('/race/repose'))

    def test_pose_without_a_scan_yet_is_refused_without_seeding(self):
        n = Fake()
        n.scan_usable = False
        self.assertFalse(n.request_repose('keyboard'))
        self.assertEqual(n.seeded, [])


class ExamDayRules(unittest.TestCase):
    text = (RACE.parents[1] / 'RUNBOOK.md').read_text()

    def section(self):
        return self.text[self.text.index('## 0. 시험 당일 순서'):self.text.index('## 1. ')]

    def test_the_three_rules_the_car_is_judged_on_are_stated(self):
        body = self.section()
        for needle in ('go` 를 치고 Enter', '리모컨 비상정지', 'clear` → `go',
                       '0.14 m 이하', 'map.yaml'):
            self.assertTrue(needle in body, 'the day order is missing %r' % needle)

    def test_the_remote_recovery_no_longer_asks_for_a_bringup_restart(self):
        body = self.section()
        self.assertIn('bringup 재시작 불필요', body)
        self.assertTrue('bringup을 다시 띄운다' not in self.text)


if __name__ == '__main__':
    unittest.main()


class RemoteEstopAutoResume(unittest.TestCase):
    def running(self, **kw):
        n = Fake(**kw)
        n.started = True
        return n

    def remote(self, n, mode, t):
        n.status = status(control_mode=mode)
        n.last_status_t = t

    def test_both_configs_turn_it_on(self):
        for name, cfg in CONFIGS.items():
            self.assertTrue(rn.rc_auto_resume_enabled(cfg), name)

    def test_remote_off_restarts_by_itself_after_the_delay(self):
        n = self.running()
        self.remote(n, 3, 100.0)
        self.assertTrue(n.remote_estop_if_needed(['remote_control_on']))
        self.assertTrue(n.estop)
        self.assertFalse(n.started)
        self.assertTrue(n.rc_resume_armed)
        self.assertFalse(n.rc_auto_resume(100.1))
        self.assertTrue(n.estop)
        self.remote(n, 1, 101.0)
        self.assertFalse(n.rc_auto_resume(101.0))
        self.assertFalse(n.estop)
        self.assertEqual(n.restart_fix, 'pending')
        self.assertFalse(n.rc_auto_resume(101.5))
        self.assertFalse(n.started)
        n.last_status_t = 102.1
        self.assertTrue(n.rc_auto_resume(102.1))
        self.assertTrue(n.started)
        self.assertFalse(n.rc_resume_armed)
        self.assertEqual(n.seeded, [(1., 2., 0.1)])
        self.assertTrue(any('GO from 리모컨 해제' in m for m in n.logs))

    def test_no_keyboard_input_is_needed(self):
        n = self.running()
        self.remote(n, 3, 100.0)
        n.remote_estop_if_needed(['remote_control_on'])
        self.remote(n, 1, 101.0)
        for t in (101.0, 101.3, 101.6, 102.0, 102.3):
            n.last_status_t = t
            n.rc_auto_resume(t)
        self.assertTrue(n.started)
        self.assertEqual(n.keys, [])

    def test_a_failed_fix_holds_and_retries(self):
        n = self.running(fix=(None, 'scan matches the map at 0.330 m', 0.33))
        self.remote(n, 3, 100.0)
        n.remote_estop_if_needed(['remote_control_on'])
        self.remote(n, 1, 101.0)
        n.rc_auto_resume(101.0)
        n.last_status_t = 102.5
        self.assertFalse(n.rc_auto_resume(102.5))
        self.assertFalse(n.started)
        self.assertTrue(n.rc_resume_armed)
        n._fix = ((1., 2., 0.1), 'refine', 0.05)
        n.restart_fix_t = 0.0
        n.last_status_t = 103.6
        self.assertTrue(n.rc_auto_resume(103.6))
        self.assertTrue(n.started)

    def test_remote_back_on_before_the_go_engages_again(self):
        n = self.running()
        self.remote(n, 3, 100.0)
        n.remote_estop_if_needed(['remote_control_on'])
        self.remote(n, 1, 101.0)
        n.rc_auto_resume(101.0)
        self.remote(n, 3, 101.5)
        n.rc_auto_resume(101.5)
        self.assertTrue(n.estop)
        self.assertTrue(n.rc_resume_armed)
        self.remote(n, 1, 102.0)
        n.rc_auto_resume(102.0)
        n.last_status_t = 102.5
        self.assertFalse(n.rc_auto_resume(102.5))
        self.assertFalse(n.started)
        n.last_status_t = 103.1
        self.assertTrue(n.rc_auto_resume(103.1))

    def test_a_moving_car_does_not_restart(self):
        n = self.running()
        self.remote(n, 3, 100.0)
        n.remote_estop_if_needed(['remote_control_on'])
        self.remote(n, 1, 101.0)
        n.rc_auto_resume(101.0)
        n.v_meas = 0.3
        n.last_status_t = 102.5
        self.assertFalse(n.rc_auto_resume(102.5))
        n.v_meas = 0.0
        n.last_status_t = 103.0
        self.assertFalse(n.rc_auto_resume(103.0))
        n.last_status_t = 103.6
        self.assertTrue(n.rc_auto_resume(103.6))

    def test_a_stale_status_does_not_release(self):
        n = self.running()
        self.remote(n, 3, 100.0)
        n.remote_estop_if_needed(['remote_control_on'])
        self.remote(n, 1, 100.0)
        self.assertFalse(n.rc_auto_resume(101.0))
        self.assertTrue(n.estop)

    def test_keyboard_stop_cancels_the_auto_restart(self):
        n = self.running()
        self.remote(n, 3, 100.0)
        n.remote_estop_if_needed(['remote_control_on'])
        n.set_estop(False, source='keyboard')
        n.set_estop(True, source='keyboard')
        self.assertFalse(n.rc_resume_armed)
        self.remote(n, 1, 101.0)
        for t in (101.0, 102.0, 103.0):
            n.last_status_t = t
            self.assertFalse(n.rc_auto_resume(t))
        self.assertTrue(n.estop)
        self.assertFalse(n.started)

    def test_a_halted_or_finished_run_never_restarts(self):
        n = self.running()
        self.remote(n, 3, 100.0)
        n.remote_estop_if_needed(['remote_control_on'])
        n.finished = True
        self.remote(n, 1, 101.0)
        self.assertFalse(n.rc_auto_resume(101.0))
        self.assertTrue(n.estop)
        self.assertFalse(n.rc_resume_armed)

    def test_switch_off_keeps_the_old_keyboard_flow(self):
        cfg = {**CFG, 'limo_status': {**CFG['limo_status'], 'rc_auto_resume': 0}}
        n = self.running(cfg=cfg)
        self.remote(n, 3, 100.0)
        n.remote_estop_if_needed(['remote_control_on'])
        self.assertFalse(n.rc_resume_armed)
        self.assertIn('clear 다음 go', n.logs[-1])
        self.remote(n, 1, 101.0)
        for t in (101.0, 102.5):
            n.last_status_t = t
            self.assertFalse(n.rc_auto_resume(t))
        self.assertTrue(n.estop)
