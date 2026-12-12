#!/usr/bin/env python3
"""One pose word, one /initialpose publisher: the race node."""
import importlib.util
import os
from pathlib import Path
import re
import sys
import unittest

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag')]

OPS_SRC = (RACE / 'tools' / 'race_ops.py').read_text()
NODE_SRC = (RACE / 'race_node_real.py').read_text()
CONSOLE_SRC = (RACE.parent / 'launch' / 'console.py').read_text()


def load_ops():
    spec = importlib.util.spec_from_file_location('race_ops', str(RACE / 'tools' / 'race_ops.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class OnlyTheNodeSeeds(unittest.TestCase):
    def test_race_ops_never_seeds_amcl(self):
        for needle in ('subprocess', 'repose_cmd', 'create_publisher', "'/initialpose'",
                       'threading'):
            self.assertNotIn(needle, OPS_SRC, 'race_ops still carries %r' % needle)
        self.assertNotIn('set_initialpose.py',
                         OPS_SRC.replace("'set_initialpose.py 를 손으로 실행한다.', flush=True)", ''))

    def test_race_ops_still_explains_what_pose_does(self):
        mod = load_ops()
        self.assertTrue(hasattr(mod, 'repose_allowed'))
        self.assertIn('주행 노드', OPS_SRC)

    def test_race_ops_refuses_with_the_same_rule_as_the_node(self):
        mod = load_ops()
        self.assertFalse(mod.repose_allowed({'state': 'run', 'started': '1', 'estop': '0'})[0])
        self.assertTrue(mod.repose_allowed({'state': 'wait', 'started': '0', 'estop': '0'})[0])

    def test_the_node_is_the_one_initialpose_publisher(self):
        self.assertEqual(len(re.findall(r"create_publisher\(\s*PoseWithCovarianceStamped", NODE_SRC)), 1)
        self.assertIn("'/initialpose'", NODE_SRC)

    def test_the_console_word_is_unchanged(self):
        self.assertIn("'pose': ('repose', True)", CONSOLE_SRC)

    def test_the_manual_tool_is_still_there_for_a_lifted_car(self):
        self.assertTrue((RACE / 'tools' / 'set_initialpose.py').is_file())
        self.assertIn('set_initialpose.py', (RACE.parents[1] / 'RUNBOOK.md').read_text())


if __name__ == '__main__':
    unittest.main()
