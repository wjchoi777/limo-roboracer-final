#!/usr/bin/env python3
"""The last trajectory check before /cmd_vel gets time enough for an Orin Nano."""
from pathlib import Path
import unittest

import yaml

RACE = Path(__file__).resolve().parents[1]
CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
SRC = (RACE / 'race_node_real.py').read_text()


class GuardBudget(unittest.TestCase):
    def test_pro_gives_the_final_check_forty_milliseconds(self):
        self.assertEqual(CFG['race']['obs2']['final_guard_budget_s'], 0.04)

    def test_the_deadline_comes_from_the_config_not_a_constant(self):
        self.assertNotIn('deadline=time.monotonic()+.012', SRC)
        self.assertIn("getattr(self,'guard_budget_s',.012)", SRC)
        self.assertIn("o2.get('final_guard_budget_s', 0.012)", SRC)


if __name__ == '__main__':
    unittest.main()
