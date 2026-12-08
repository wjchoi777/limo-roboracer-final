#!/usr/bin/env python3
"""Construct real ROS launch actions without executing a driver or mapper."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.utilities import perform_substitutions

REPO = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location(
    'mapping_launch_under_test', REPO / 'real/launch/mapping.launch.py')
MAPPING = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MAPPING)
SPEC_RACE = importlib.util.spec_from_file_location(
    'race_launch_under_test', REPO / 'real/launch/race.launch.py')
RACING = importlib.util.module_from_spec(SPEC_RACE)
SPEC_RACE.loader.exec_module(RACING)


def default_context(module):
    context = LaunchContext()
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = perform_substitutions(
                context, entity.default_value)
    return context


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
                        with patch.object(MAPPING.lo, 'logdir', return_value=logdir), \
                                patch.object(MAPPING.lo, 'map_dir', return_value=str(Path(logdir) / 'map')):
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

    def test_default_mapping_uses_track_and_invalidates_old_readiness(self):
        import map_session
        with tempfile.TemporaryDirectory() as directory:
            context = default_context(MAPPING)
            with patch.object(MAPPING.lo, 'logdir', return_value=directory), \
                    patch.object(MAPPING.lo, 'map_dir', return_value=directory):
                actions = MAPPING.dispatch(context)
            process = next(a for a in actions if isinstance(a, ExecuteProcess))
            cmd = [perform_substitutions(context, token) for token in process.cmd]
            self.assertEqual(cmd[cmd.index('--map-name') + 1], 'track')
            self.assertEqual(map_session.read(directory)['stage'], 'mapping_requested')

    def test_race_defaults_to_track_and_one_metre_per_second_after_pass(self):
        from test_map_session import ready
        with tempfile.TemporaryDirectory() as directory:
            ready(directory)
            with patch.object(RACING.lo, 'map_dir', return_value=directory), \
                    patch.object(RACING.lo, 'logdir', return_value=directory), \
                    patch.object(RACING.rc, 'start'), \
                    patch.object(RACING, 'ExecuteProcess', side_effect=ExecuteProcess) as factory:
                RACING.setup(default_context(RACING))
            self.assertEqual(factory.call_count, 3)
            for call in factory.call_args_list:
                cmd = call.kwargs['cmd']
                self.assertEqual(cmd[cmd.index('--map-name') + 1], 'track')
                if 'race_node_real.py' in cmd[2]:
                    self.assertEqual(cmd[cmd.index('--speed-cap') + 1], '1.0')

    def test_race_refuses_failed_build_before_constructing_any_process(self):
        import map_session
        from test_map_session import ready
        with tempfile.TemporaryDirectory() as directory:
            ready(directory)
            map_session.request_build(directory)
            with patch.object(RACING.lo, 'map_dir', return_value=directory), \
                    patch.object(RACING, 'ExecuteProcess') as factory:
                with self.assertRaisesRegex(RuntimeError, '출발 거부'):
                    RACING.setup(default_context(RACING))
            factory.assert_not_called()

    def test_race_seeds_amcl_at_the_passed_official_map_start(self):
        import map_session
        from test_map_session import inputs
        with tempfile.TemporaryDirectory() as directory:
            inputs(directory)
            map_session.register_official(directory, [-1.0, 2.0, -1.57])
            generation = map_session.begin_build(directory)
            output = Path(directory) / 'global_path.npz'
            np.savez(output, meta_verdict='PASS')
            map_session.finish_build(directory, generation, dict(verdict='PASS', out=output))
            context = default_context(RACING)
            context.launch_configurations['map_name'] = 'exam'
            with patch.object(RACING.lo, 'map_dir', return_value=directory), \
                    patch.object(RACING.lo, 'logdir', return_value=directory), \
                    patch.object(RACING.rc, 'start'), \
                    patch.object(RACING, 'ExecuteProcess', side_effect=ExecuteProcess) as factory:
                RACING.setup(context)
            amcl = factory.call_args_list[0].kwargs['cmd']
            self.assertIn('--initial-pose=-1.0,2.0,-1.57', amcl)
            self.assertEqual(amcl[amcl.index('--map-name') + 1], 'exam')


if __name__ == '__main__':
    unittest.main()
