#!/usr/bin/env python3
"""The bringup pins the ydlidar scan from the repo config, never from the robot's files."""
import math
from pathlib import Path
import sys
import unittest

import yaml

LAUNCH = Path(__file__).resolve().parents[2] / 'launch'
CONFIG = Path(__file__).resolve().parents[2] / 'config'
sys.path.insert(0, str(LAUNCH))
import bringup_parts as bp

CFG = {name: yaml.safe_load((CONFIG / fname).read_text())
       for name, fname in (('PRO', 'robot.yaml'), ('LIMO1', 'default_LIMO1.yaml'))}


class SpecFromConfig(unittest.TestCase):
    def test_pro_asks_for_the_measured_fov_rate_and_sample_rate(self):
        spec = bp.ydlidar_spec(CFG['PRO'])
        self.assertEqual(spec['angle_min'], -110.0)
        self.assertEqual(spec['angle_max'], 110.0)
        self.assertEqual(spec['frequency'], 10.0)
        self.assertEqual(spec['sample_rate'], 4)
        self.assertEqual(spec['range_min'], 0.01)
        self.assertEqual(spec['range_max'], 64.0)

    def test_limo1_asks_for_its_own_profile(self):
        spec = bp.ydlidar_spec(CFG['LIMO1'])
        self.assertEqual((spec['angle_min'], spec['angle_max']), (-90.0, 90.0))
        self.assertEqual((spec['frequency'], spec['sample_rate']), (8.0, 3))

    def test_the_spec_reproduces_the_beam_count_in_the_config(self):
        for name, cfg in CFG.items():
            lid = cfg['lidar']
            spec = bp.ydlidar_spec(cfg)
            span = math.radians(spec['angle_max'] - spec['angle_min'])
            self.assertAlmostEqual(span / lid['angle_increment_rad'] + 1, lid['beams'],
                                   delta=1.0, msg=name)

    def test_an_explicit_driver_block_wins(self):
        cfg = {'lidar': dict(CFG['PRO']['lidar'], driver={'sample_rate': 9, 'port': '/dev/x'})}
        spec = bp.ydlidar_spec(cfg)
        self.assertEqual(spec['sample_rate'], 9)
        self.assertEqual(spec['port'], '/dev/x')

    def test_no_lidar_block_means_no_spec(self):
        self.assertEqual(bp.ydlidar_spec({}), {})


class MergeKeepsTheRobotFile(unittest.TestCase):
    base_text = ('ydlidar_ros2_driver_node:\n  ros__parameters:\n'
                 '    port: /dev/ydlidar\n    baudrate: 115200\n    lidar_type: 1\n'
                 '    angle_min: -180.0\n    angle_max: 180.0\n    frequency: 8.0\n'
                 '    sample_rate: 3\n    range_min: 0.1\n    range_max: 12.0\n')

    def plan(self, tmp):
        src = tmp / 'ydlidar.yaml'
        src.write_text(self.base_text)
        node, base = bp.read_params(str(src))
        spec = bp.ydlidar_spec(CFG['PRO'])
        return src, node, base, spec

    def test_hardware_keys_survive_and_ours_override(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            src, node, base, spec = self.plan(Path(d))
            merged = bp.merge_params(base, spec)
            self.assertEqual(node, 'ydlidar_ros2_driver_node')
            self.assertEqual(merged['port'], '/dev/ydlidar')
            self.assertEqual(merged['baudrate'], 115200)
            self.assertEqual(merged['lidar_type'], 1)
            self.assertEqual(merged['angle_min'], -110.0)
            self.assertEqual(merged['frequency'], 10.0)
            out = Path(bp.write_params(str(Path(d) / 'out.yaml'), node, merged))
            again_node, again = bp.read_params(str(out))
            self.assertEqual(again_node, node)
            self.assertEqual(again['angle_min'], -110.0)
            self.assertEqual(again['port'], '/dev/ydlidar')
            self.assertEqual(src.read_text(), self.base_text)

    def test_one_banner_line_names_every_difference(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            _, node, base, spec = self.plan(Path(d))
            diff = bp.params_diff(base, spec)
            line = bp.lidar_banner_line('/tmp/x.yaml', diff, node)
            self.assertEqual(len(line.splitlines()), 1)
            for needle in ('angle_min -110.0', 'angle_max 110.0', 'frequency 10.0',
                           'sample_rate 4', 'range_max 64.0'):
                self.assertIn(needle, line)
            self.assertIn('로봇 -180.0', line)

    def test_same_values_say_so_in_one_line(self):
        base = dict(bp.ydlidar_spec(CFG['PRO']))
        line = bp.lidar_banner_line('/tmp/x.yaml', bp.params_diff(base, base))
        self.assertEqual(len(line.splitlines()), 1)
        self.assertIn('같다', line)

    def test_a_missing_params_file_warns_in_one_line(self):
        line = bp.lidar_banner_line(None, [], why='params 파일을 찾지 못했다')
        self.assertEqual(len(line.splitlines()), 1)
        self.assertTrue(line.startswith('WARNING'))

    def test_a_flat_params_file_is_still_readable(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            src = Path(d) / 'flat.yaml'
            src.write_text('angle_min: -180.0\nfrequency: 8.0\n')
            node, base = bp.read_params(str(src))
            self.assertIsNone(node)
            self.assertEqual(base['frequency'], 8.0)


class LaunchWiring(unittest.TestCase):
    text = (LAUNCH / 'bringup.launch.py').read_text()

    def test_the_node_runs_with_our_merged_params_when_they_exist(self):
        self.assertIn("parameters=[lidar_plan['params_path']]", self.text)
        self.assertIn('bp.YDLIDAR_NODE[0]', self.text)

    def test_the_robot_launch_stays_as_the_fallback(self):
        self.assertIn("PythonLaunchDescriptionSource(by_kind['lidar']['path'])", self.text)

    def test_the_params_search_never_blocks_bringup(self):
        self.assertIn("if not f['path'] and f['kind'] != 'lidar_params'", self.text)

    def test_the_merged_file_is_written_under_logs(self):
        self.assertIn("lo.logdir(repo), 'ydlidar_params.yaml'", self.text)

    def test_nothing_writes_into_the_robot_workspace(self):
        for bad in ('wego_ws', '/opt/ros/humble/share'):
            self.assertNotIn(bad, self.text)


if __name__ == '__main__':
    unittest.main()
