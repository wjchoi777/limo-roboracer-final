#!/usr/bin/env python3
"""Start on a map that does not quite match, by lowering the grade, not refusing.

12/12: the map was off by about 0.3 m, the laser-to-map cost never came under
0.14 m, and the car refused to start at all. A pose that is wrong along the
corridor is also invisible to this metric, so the 0.14 m limit is a quality
bar, not a safety one. Above hard_m the cost can no longer tell a map error
from standing somewhere else entirely, so that stays a refusal.
"""
import math
import os
from pathlib import Path
import sys
import types
import unittest

import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag')]
import race_node_real as rn

CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
CFG1 = yaml.safe_load((RACE.parent / 'config/default_LIMO1.yaml').read_text())


class HardLimit(unittest.TestCase):
    def test_the_config_value_is_used(self):
        self.assertEqual(rn.start_match_hard(0.35, {}), 0.35)

    def test_the_operator_can_raise_it(self):
        self.assertEqual(rn.start_match_hard(0.35, {'LIMO_START_MATCH_MAX': '0.6'}), 0.6)

    def test_it_can_never_be_lowered_below_the_config(self):
        self.assertEqual(rn.start_match_hard(0.35, {'LIMO_START_MATCH_MAX': '0.1'}), 0.35)

    def test_rubbish_is_ignored(self):
        for bad in ('', 'abc', 'nan', 'inf', '-1'):
            self.assertEqual(rn.start_match_hard(0.35, {'LIMO_START_MATCH_MAX': bad}), 0.35)


def node(**kw):
    n = types.SimpleNamespace(
        match_max=0.14, match_hard=0.35, degraded_enable=True, degraded_grace_s=10.0,
        degraded_since=None, degraded_match=None, degraded_logged=False,
        match_cost=None, logs=[])
    n.log = n.logs.append
    for k, v in kw.items():
        setattr(n, k, v)
    return n


def gate(n, now, cost, cov_ok=True):
    n.match_cost = cost
    return rn.match_gate_ok(n, now, cov_ok)


class TheGrade(unittest.TestCase):
    def test_a_good_match_passes_at_once(self):
        n = node()
        self.assertTrue(gate(n, 100.0, 0.058))
        self.assertIsNone(n.degraded_match)

    def test_a_poor_match_waits_the_grace_and_then_passes(self):
        n = node()
        self.assertFalse(gate(n, 100.0, 0.22))
        self.assertFalse(gate(n, 105.0, 0.22))
        self.assertTrue(gate(n, 110.1, 0.22))
        self.assertAlmostEqual(n.degraded_match, 0.22)
        self.assertTrue(any('등급을 낮춰' in m for m in n.logs))

    def test_the_grace_restarts_if_the_match_recovers(self):
        n = node()
        gate(n, 100.0, 0.22)
        self.assertTrue(gate(n, 101.0, 0.10))
        self.assertIsNone(n.degraded_since)
        self.assertFalse(gate(n, 102.0, 0.22))
        self.assertTrue(gate(n, 112.1, 0.22))

    def test_an_unconverged_covariance_never_starts_the_grace(self):
        n = node()
        self.assertFalse(gate(n, 100.0, 0.22, cov_ok=False))
        self.assertIsNone(n.degraded_since)
        self.assertFalse(gate(n, 120.0, 0.22, cov_ok=False))

    def test_over_the_hard_limit_is_still_refused(self):
        n = node()
        for t in (100.0, 110.0, 200.0):
            self.assertFalse(gate(n, t, 0.42))
        self.assertIsNone(n.degraded_match)

    def test_the_operator_limit_lets_a_worse_map_through(self):
        n = node(match_hard=0.60)
        self.assertFalse(gate(n, 100.0, 0.42))
        self.assertTrue(gate(n, 110.1, 0.42))

    def test_no_cost_yet_is_not_a_verdict(self):
        # The self check refuses a missing comparison on its own; this gate
        # must not turn "no scan yet" into "not converged".
        n = node()
        self.assertTrue(gate(n, 100.0, None))

    def test_the_switch_keeps_the_old_hard_refusal(self):
        n = node(degraded_enable=False)
        self.assertFalse(gate(n, 100.0, 0.22))
        self.assertFalse(gate(n, 200.0, 0.22))

    def test_it_says_the_grade_only_once(self):
        n = node()
        gate(n, 100.0, 0.22)
        gate(n, 110.1, 0.22)
        gate(n, 111.0, 0.22)
        gate(n, 112.0, 0.22)
        self.assertEqual(sum('등급을 낮춰' in m for m in n.logs), 1)


class Wiring(unittest.TestCase):
    src = (RACE / 'race_node_real.py').read_text()

    def test_the_convergence_gate_uses_it(self):
        body = self.src[self.src.index('def localization_converged'):
                        self.src.index('def wait_for_localization')]
        self.assertIn('match_gate_ok(self, now', body)
        self.assertNotIn('mc > getattr(self, \'match_max\', 0.14)', body)

    def test_the_self_check_warns_instead_of_failing_when_degraded(self):
        body = self.src[self.src.index('def selfcheck'):self.src.index('def align_backend_note')]
        self.assertIn('self.degraded_match', body)
        self.assertIn('WARNING', body)

    def test_go_may_start_without_a_reseed_when_degraded(self):
        body = self.src[self.src.index('def restart_pose_fix'):self.src.index('def request_go')]
        self.assertIn('self.degraded_match', body)
        self.assertIn('등급', body)

    def test_the_degraded_branch_itself_never_reseeds_the_pose(self):
        body = self.src[self.src.index('def restart_pose_fix'):self.src.index('def request_go')]
        branch = body[body.index("prop is None and getattr(self, 'degraded_match'"):]
        branch = branch[:branch.index('return True')]
        self.assertNotIn('reseed_pose', branch)
        # the normal path still re-seeds on a verified fix
        self.assertIn('self.reseed_pose(prop)', body)

    def test_the_state_and_the_report_carry_it(self):
        self.assertIn("'degraded_match'", self.src)
        self.assertIn('degraded=', self.src)


class ConfigValues(unittest.TestCase):
    def test_both_configs_carry_the_block(self):
        for name, cfg in (('PRO', CFG), ('LIMO1', CFG1)):
            dg = cfg['race']['selfcheck']['degraded_start']
            self.assertEqual(dg['enable'], 1, name)
            self.assertEqual(dg['warn_m'], 0.14, name)
            self.assertEqual(dg['hard_m'], 0.35, name)
            self.assertEqual(dg['grace_s'], 10.0, name)
            self.assertEqual(cfg['race']['selfcheck']['match_max_m'], 0.14, name)


if __name__ == '__main__':
    unittest.main()
