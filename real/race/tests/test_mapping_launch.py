#!/usr/bin/env python3
"""Construct real ROS launch actions without executing a driver or mapper."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.utilities import perform_substitutions

REPO = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location(
    'mapping_launch_under_test', REPO / 'real/launch/mapping.launch.py')
MAPPING = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MAPPING)


class MappingLaunchTests(unittest.TestCase):
    def test_both_dispatch_modes_keep_the_new_map_and_log_directory(self):
        with tempfile.TemporaryDirectory() as logdir:
            for path_only in ('false', 'true'):
                for fast in ('false', 'true'):
                    with self.subTest(path_only=path_only, fast=fast):
                        context = LaunchContext()
                        context.launch_configurations.update(
                            map_name='field_fresh_launch_test', duration='120',
                            sim='false', fast_path=fast, path_only=path_only)
                        with patch.object(MAPPING.lo, 'logdir', return_value=logdir):
                            actions = MAPPING.dispatch(context)
                        processes = [a for a in actions if isinstance(a, ExecuteProcess)]
                        self.assertEqual(len(processes), 1)
                        self.assertEqual(sum(isinstance(a, RegisterEventHandler)
                                             for a in actions), 1)
                        cmd = [perform_substitutions(context, token)
                               for token in processes[0].cmd]
                        script = ('precompute_real.py' if path_only == 'true'
                                  else 'mapping_real.py')
                        self.assertEqual(cmd[2], str(REPO / 'real/race' / script))
                        self.assertEqual(cmd[cmd.index('--map-name') + 1],
                                         'field_fresh_launch_test')
                        self.assertEqual(cmd[cmd.index('--logdir') + 1], logdir)
                        self.assertNotIn('--sim', cmd)
                        if path_only == 'false':
                            self.assertEqual(cmd[cmd.index('--duration') + 1], '120')
                        switch = '--fast' if path_only == 'true' else '--fast-precompute'
                        self.assertEqual(switch in cmd, fast == 'true')


if __name__ == '__main__':
    unittest.main()
