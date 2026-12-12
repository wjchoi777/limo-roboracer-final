#!/usr/bin/env python3
"""The covariance gate belongs in the path frame.

Along a corridor the laser cannot see where the car is, so AMCL's position
covariance grows in the travel direction while the lateral estimate stays
tight. The old gate compared raw xx/yy against one limit, so a legitimate
along-corridor spread stopped the car: 12/12 cov_yy 0.18-0.25 -> stop ->
re-seed -> drive -> stop. Lateral error and the collision margins depend on
the ACROSS component and yaw, so those keep the old limit.
"""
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
CFG1 = yaml.safe_load((RACE.parent / 'config/default_LIMO1.yaml').read_text())


class Rotation(unittest.TestCase):
    def split(self, xx, yy, xy, heading):
        return rn.cov_along_across(xx, yy, xy, heading)

    def test_a_corridor_along_x_puts_xx_in_along(self):
        along, across = self.split(0.40, 0.01, 0.0, 0.0)
        self.assertAlmostEqual(along, 0.40)
        self.assertAlmostEqual(across, 0.01)

    def test_a_corridor_along_y_puts_yy_in_along(self):
        along, across = self.split(0.01, 0.40, 0.0, math.pi / 2)
        self.assertAlmostEqual(along, 0.40)
        self.assertAlmostEqual(across, 0.01)

    def test_a_diagonal_corridor_uses_the_cross_term(self):
        along, across = self.split(0.205, 0.205, 0.195, math.pi / 4)
        self.assertAlmostEqual(along, 0.40)
        self.assertAlmostEqual(across, 0.01)

    def test_the_trace_is_preserved(self):
        for heading in (0.0, 0.3, 1.0, 2.5, -1.2):
            along, across = self.split(0.21, 0.13, 0.05, heading)
            self.assertAlmostEqual(along + across, 0.34, places=9)

    def test_both_components_stay_non_negative(self):
        along, across = self.split(0.0, 0.0, 0.0, 0.7)
        self.assertEqual((along, across), (0.0, 0.0))


class Gate(unittest.TestCase):
    def gate(self, cov, xy=0.0, heading=0.0, along_max=0.60, cxy=0.25, caa=0.20):
        return rn.cov_gate_ok(cov, xy, heading, cxy, caa, along_max)

    def test_an_along_corridor_spread_is_trusted(self):
        ok, along, across = self.gate((0.40, 0.01, 0.02))
        self.assertTrue(ok)
        self.assertAlmostEqual(along, 0.40)
        self.assertAlmostEqual(across, 0.01)

    def test_the_12_12_value_no_longer_stops_the_car(self):
        self.assertTrue(self.gate((0.01, 0.268, 0.0), heading=math.pi / 2)[0])

    def test_a_lateral_spread_still_stops_the_car(self):
        self.assertFalse(self.gate((0.01, 0.40, 0.0))[0])
        self.assertFalse(self.gate((0.40, 0.01, 0.0), heading=math.pi / 2)[0])

    def test_a_yaw_spread_still_stops_the_car(self):
        self.assertFalse(self.gate((0.01, 0.01, 0.25))[0])

    def test_a_huge_along_spread_still_stops_the_car(self):
        self.assertFalse(self.gate((0.80, 0.01, 0.02))[0])

    def test_nonfinite_is_never_trusted(self):
        self.assertFalse(self.gate((float('nan'), 0.01, 0.01))[0])
        self.assertFalse(self.gate((0.01, float('inf'), 0.01))[0])

    def test_no_covariance_is_not_a_verdict(self):
        self.assertEqual(rn.cov_gate_ok(None, 0.0, 0.0, 0.25, 0.20, 0.60), (None, None, None))


class WiringAndConfig(unittest.TestCase):
    src = (RACE / 'race_node_real.py').read_text()

    def test_every_gate_goes_through_the_helper(self):
        self.assertEqual(self.src.count('cov_gate_ok('), 5)
        for old in ("cov[0] > float(self.sck.get('cov_xy_max', .25))",
                    "cov[0] > cxy or cov[1] > cxy"):
            self.assertNotIn(old, self.src)

    def test_the_driving_gate_uses_the_path_heading(self):
        self.assertIn('cov_heading(self', self.src)

    def test_the_csv_carries_both_components(self):
        self.assertIn('cov_along', rn.CSV_COLS)
        self.assertIn('cov_across', rn.CSV_COLS)

    def test_both_configs_carry_the_along_limit(self):
        for name, cfg in (('PRO', CFG), ('LIMO1', CFG1)):
            sck = cfg['race']['selfcheck']
            self.assertEqual(sck['cov_along_max'], 0.60, name)
            self.assertEqual(sck['cov_xy_max'], 0.25, name)
            self.assertEqual(sck['cov_yaw_max'], 0.20, name)


if __name__ == '__main__':
    unittest.main()
