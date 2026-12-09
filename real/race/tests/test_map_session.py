#!/usr/bin/env python3
"""Fresh temporary artifacts only; no ROS nodes, existing maps or driving."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np

RACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACE))
sys.path.insert(0, str(RACE.parent / 'launch'))
import map_session as ms
import limo_ops as lo
import official_map
import racelib as rl
from tools.check_official_map import pose_from_drag


def inputs(directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    (directory / 'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0,0,0]\n')
    (directory / 'map.pgm').write_bytes(b'P5\n2 2\n255\n\xff\xff\xff\xff')
    np.save(directory / 'map_traj.npy', np.zeros((20, 3)))


def ready(directory):
    ms.begin_mapping(directory)
    inputs(directory)
    ms.mapping_saved(directory)
    generation = ms.begin_build(directory)
    np.savez(Path(directory) / 'global_path.npz', meta_verdict=np.asarray('PASS'))
    ms.finish_build(directory, generation,
                    dict(verdict='PASS', out=str(Path(directory) / 'global_path.npz')))


class MapSessionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.directory = Path(self.tmp.name) / 'track'

    def test_old_files_without_a_current_session_do_not_authorize_driving(self):
        inputs(self.directory)
        (self.directory / 'global_path.npz').write_bytes(b'old')
        with self.assertRaises(RuntimeError):
            ms.require_ready(self.directory)

    def test_offline_drag_uses_map_origin_and_ros_heading(self):
        free = np.zeros((12, 20), dtype=bool)
        free[4, 6] = True
        origin = (-1., 3., 0.)
        np.testing.assert_allclose(
            pose_from_drag([6.5, 4.5, 6.5, 1.5], free, .1, origin),
            [-.35, 3.75, np.pi / 2])
        np.testing.assert_allclose(
            pose_from_drag([6.5, 4.5, 6.5, 7.5], free, .1, origin),
            [-.35, 3.75, -np.pi / 2])
        with self.assertRaises(ValueError):
            pose_from_drag([7.5, 4.5, 7.5, 1.5], free, .1, origin)
        with self.assertRaises(ValueError):
            pose_from_drag([6.5, 4.5, 6.5, 4.5], free, .1, origin)

    def test_mapping_failure_preserves_old_artifacts_but_blocks_them(self):
        ready(self.directory)
        old = (self.directory / 'global_path.npz').read_bytes()
        state = ms.begin_mapping(self.directory)
        self.assertFalse((self.directory / 'global_path.npz').exists())
        self.assertFalse((self.directory / 'map_traj.npy').exists())
        self.assertEqual((self.directory / 'previous' / state['generation'] /
                          'global_path.npz').read_bytes(), old)
        with self.assertRaises(RuntimeError):
            ms.begin_build(self.directory)
        with self.assertRaises(RuntimeError):
            ms.require_ready(self.directory)

    def test_incomplete_mapping_cannot_reuse_an_old_trajectory(self):
        ready(self.directory)
        ms.begin_mapping(self.directory)
        inputs(self.directory)
        (self.directory / 'map_traj.npy').unlink()
        with self.assertRaises(OSError):
            ms.mapping_saved(self.directory)
        with self.assertRaises(RuntimeError):
            ms.require_ready(self.directory)

    def test_pass_authorizes_exactly_the_current_artifacts(self):
        ready(self.directory)
        self.assertEqual(ms.require_ready(self.directory)['stage'], 'ready')
        (self.directory / 'map.pgm').write_bytes(b'changed')
        with self.assertRaisesRegex(RuntimeError, 'changed'):
            ms.require_ready(self.directory)

    def test_interrupted_build_revokes_the_previous_pass(self):
        ready(self.directory)
        ms.request_build(self.directory)
        self.assertTrue((self.directory / 'global_path.npz').is_file())
        with self.assertRaises(RuntimeError):
            ms.require_ready(self.directory)

    def test_warn_and_replaced_path_cannot_start(self):
        ready(self.directory)
        generation = ms.begin_build(self.directory)
        self.assertFalse(ms.finish_build(self.directory, generation,
                                        dict(verdict='WARN', out='unused')))
        with self.assertRaises(RuntimeError):
            ms.require_ready(self.directory)
        ready(self.directory)
        (self.directory / 'global_path.npz').write_bytes(b'replaced')
        with self.assertRaisesRegex(RuntimeError, 'latest PASS'):
            ms.require_ready(self.directory)

    def test_a_superseded_builder_and_mapper_cannot_mark_the_new_session_ready(self):
        ready(self.directory)
        generation = ms.begin_build(self.directory)
        ms.begin_mapping(self.directory)
        with self.assertRaisesRegex(RuntimeError, 'newer mapping'):
            ms.finish_build(self.directory, generation, dict(verdict='PASS'))
        with self.assertRaisesRegex(RuntimeError, 'newer mapping'):
            ms.mapping_saved(self.directory, generation)

    def test_direct_race_loader_rejects_failed_session_even_with_force(self):
        import race_node_real as rn
        ready(self.directory)
        ms.request_mapping(self.directory)
        with patch.object(rn, 'MAPS_DIR', self.tmp.name):
            with self.assertRaises(SystemExit) as result:
                rn.load_bundle(SimpleNamespace(sim=False, cfg={}),
                               SimpleNamespace(map_name='track', force=True))
        self.assertEqual(result.exception.code, 2)

    def test_path_target_is_checked_in_addition_to_driver_limit(self):
        score = dict(maxk=1.41, minclr=.2, pathclr=.3)
        self.assertTrue(any('path limit' in f for f in rl.candidate_fails(
            score, dict(path_kappa_cap=1.4, kappa_steer_cap=2.054))))

    def _refused(self, module):
        ready(self.directory)
        before = ms.read(self.directory)
        path = (self.directory / 'global_path.npz').read_bytes()
        code = ('import sys\n'
                "sys.path[:0] = ['real/race', 'real/diag']\n"
                'import %s as target\n'
                'target.MAPS_DIR = %r\n'
                "sys.argv = ['%s', '--map-name', 'track', '--config', %r]\n"
                'sys.exit(target.main())\n'
                % (module, str(self.directory.parent), module,
                   str(self.directory / 'no_such_config.yaml')))
        out = subprocess.run([sys.executable, '-c', code], cwd=str(RACE.parents[1]),
                             capture_output=True, text=True, timeout=300)
        self.assertNotEqual(out.returncode, 0, out.stdout + out.stderr)
        self.assertEqual((self.directory / 'global_path.npz').read_bytes(), path)
        self.assertEqual(ms.read(self.directory), before)
        ms.require_ready(self.directory)

    def test_refused_mapping_keeps_the_previous_authorization(self):
        self._refused('mapping_real')

    def test_refused_path_build_keeps_the_previous_authorization(self):
        self._refused('precompute_real')

    def test_launch_log_directories_are_unique(self):
        with patch.dict('os.environ', {}, clear=True):
            first, second = lo.logdir(self.tmp.name), lo.logdir(self.tmp.name)
            self.assertNotEqual(first, second)
            self.assertEqual(Path(first).stat().st_mode & 0o777, 0o755)

    def write_official_map(self, image, origin=(-4, -4, 0)):
        self.directory.mkdir(exist_ok=True)
        rl.save_pgm(self.directory / 'map.pgm', image)
        (self.directory / 'map.yaml').write_text(
            'image: map.pgm\nresolution: 0.05\norigin: %s\n' % list(origin))

    def official_command(self, *args):
        code = ('import precompute_real\n'
                'precompute_real.MAPS_DIR = %r\n'
                'raise SystemExit(precompute_real.main())\n' % self.tmp.name)
        return [sys.executable, '-u', '-c', code, '--model', 'PRO', '--fast',
                '--map-name', self.directory.name, '--logdir', str(Path(self.tmp.name) / 'logs'),
                *args]

    def build_official(self, free, yaw=1.5707963267948966):
        self.write_official_map(free * 255)
        return subprocess.run(
            self.official_command('--official-start', '2', '0', str(yaw)),
            cwd=str(RACE.parents[1]), env={**os.environ, 'PYTHONPATH': str(RACE)},
            capture_output=True, text=True, timeout=20)

    def test_rviz_pose_builds_and_saves_the_official_route_without_typed_coordinates(self):
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile

        grid = -4 + (np.arange(160) + .5) * .05
        radius = np.hypot(grid[:, None], grid[None, :])
        image = np.where((radius > 1.4) & (radius < 2.6), 255, 0)
        image[0, 1] = 205
        self.write_official_map(image)
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        node = rclpy.create_node('official_map_test_rviz')
        self.addCleanup(node.destroy_node)
        maps = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/map', maps.append, qos)
        poses = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        with subprocess.Popen(self.official_command('--rviz-start'), cwd=str(RACE.parents[1]),
                              env={**os.environ, 'PYTHONPATH': str(RACE)}, text=True,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as proc:
            try:
                until = time.monotonic() + 8.0
                while not (maps and poses.get_subscription_count()) and time.monotonic() < until:
                    if proc.poll() is not None:
                        self.fail(proc.communicate(timeout=2)[0])
                    rclpy.spin_once(node, timeout_sec=0.05)
                self.assertTrue(maps and poses.get_subscription_count())
                preview = maps[0]
                self.assertEqual(preview.header.frame_id, 'map')
                self.assertEqual((preview.info.width, preview.info.height), (160, 160))
                self.assertEqual(preview.data[159 * 160 + 1], -1)
                start = PoseWithCovarianceStamped()
                start.header.frame_id = 'odom'
                start.pose.pose.position.x = 2.0
                start.pose.pose.orientation.z = float(np.sin(np.pi / 4))
                start.pose.pose.orientation.w = float(np.cos(np.pi / 4))
                poses.publish(start)
                start.header.frame_id = 'map'
                poses.publish(start)
                log, _ = proc.communicate(timeout=15)
                self.assertEqual(proc.returncode, 0, log)
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait(timeout=5)
        self.assertIn('Fixed Frame', log)
        self.assertIn('RViz 시작 자세', log)
        np.testing.assert_allclose(ms.require_ready(self.directory)['official_start'],
                                   [2., 0., np.pi / 2])

    def test_rviz_selection_cannot_authorize_a_map_changed_during_preview(self):
        self.write_official_map(np.full((8, 8), 255))
        image = self.directory / 'map.pgm'
        expected = {'map.pgm': ms.digest(image)}
        rl.save_pgm(image, np.zeros((8, 8)))
        with self.assertRaisesRegex(RuntimeError, 'changed while picking the start'):
            ms.register_official(self.directory, [0., 0., 0.], expected)
        with self.assertRaises(RuntimeError):
            ms.require_ready(self.directory)

    def test_official_map_builds_a_checked_route_without_a_recording(self):
        import race_node_real as rn
        grid = -4 + (np.arange(160) + .5) * .05
        radius = np.hypot(grid[:, None], grid[None, :])
        free = ((radius > 1.4) & (radius < 2.6)) | (radius > 2.8)
        for direction in (1, -1):
            with self.subTest(direction=direction):
                yaw = direction * np.pi / 2
                result = self.build_official(free, yaw)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertEqual(ms.require_ready(self.directory)['official_start'], [2., 0., yaw])
                self.assertFalse((self.directory / 'map_traj.npy').exists())
                path, meta = rl.load_global_path(self.directory / 'global_path.npz')
                self.assertEqual(meta['seed'], 'official')
                xy = path['path_xy']
                idx = np.linalg.norm(xy - [2., 0.], axis=1).argmin()
                self.assertGreater(direction * np.sin(path['path_heading'][idx]), .9)
        with patch.object(rn, 'MAPS_DIR', self.tmp.name):
            bundle = rn.load_bundle(SimpleNamespace(sim=False, cfg={}),
                                    SimpleNamespace(map_name=self.directory.name, path_npz=None,
                                                    map_yaml=None, force=False, sim=False))
        self.assertTrue(np.all(bundle['field'].clearance_pts(bundle['path_xy']) > 0.))
        (self.directory / 'start_pose.yaml').write_text('race_initial: [2,0,0]\n')
        with self.assertRaisesRegex(RuntimeError, 'official start pose changed'):
            ms.require_ready(self.directory)

    def test_official_map_rejects_an_open_room_and_an_ambiguous_loop(self):
        grid = -4 + (np.arange(160) + .5) * .05
        x, y = np.meshgrid(grid, grid)
        room = x*x + y*y < 2.6**2
        islands = (np.hypot(x - .8, y) < .4) | (np.hypot(x + .8, y) < .4)
        for free in (room, room & ~islands):
            result = self.build_official(free)
            self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
            self.assertIn('single inner boundary', result.stdout)
            with self.assertRaises(RuntimeError):
                ms.require_ready(self.directory)

    def test_official_map_keeps_islands_in_clearance_checks(self):
        grid = -5.5 + (np.arange(220) + .5) * .05
        x, y = np.meshgrid(grid, grid)
        radius = np.hypot(x, y)
        free = (radius > 2.95) & (radius < 4.15)
        clean = np.where(free, 255, 0).astype(np.uint8)
        speck = (abs(x) < .05) & (abs(y - 3.55) < .05)
        box = (abs(x) < .15) & (abs(y - 3.55) < .15)
        extra = (abs(x) < .05) & (abs(y + 3.55) < .05)
        unknown = clean.copy()
        unknown[180, 110] = 205
        cases = {
            'clean': clean,
            'occupied spot': np.where(speck, 0, clean),
            'unknown pixel': unknown,
            'static box': np.where(box, 0, clean),
            'multiple spots': np.where(speck | extra, 0, clean),
        }
        start = (3.55, 0., np.pi / 2)
        origin = (-5.5, -5.5, 0.)
        expected = official_map.center_loop(rl.WallField(free, .05, origin), ~free, start)[0]
        orthogonal = (np.roll(free, 1, axis=0) & np.roll(free, -1, axis=0)
                      & np.roll(free, 1, axis=1) & np.roll(free, -1, axis=1))
        diagonal = np.roll(free, (1, 1), axis=(0, 1))
        row, col = np.argwhere(free & orthogonal & ~diagonal)[0]
        near_wall = free.copy()
        near_wall[row, col] = False
        near_wall_seed = official_map.center_loop(rl.WallField(near_wall, .05, origin),
                                                  ~free, start)[0]
        np.testing.assert_array_equal(near_wall_seed, expected)
        for name, image in cases.items():
            with self.subTest(name=name):
                known_free = image == 255
                field = rl.WallField(known_free, .05, origin)
                seed, inside, turns = official_map.center_loop(field, image == 0, start)
                np.testing.assert_array_equal(seed, expected)
                np.testing.assert_array_equal(field.free, known_free)
                self.write_official_map(image, origin)
                result = subprocess.run(
                    self.official_command('--official-start', *map(str, start)),
                    cwd=str(RACE.parents[1]), env={**os.environ, 'PYTHONPATH': str(RACE)},
                    capture_output=True, text=True, timeout=30)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertIn('PASS', result.stdout)
                ms.require_ready(self.directory)
                if name == 'occupied spot':
                    import race_node_real as rn
                    args = SimpleNamespace(map_name=self.directory.name, path_npz=None,
                                           map_yaml=None, force=False, sim=False, no_avoid=False)
                    session = SimpleNamespace(sim=False, cfg={})
                    with patch.object(rn, 'MAPS_DIR', self.tmp.name):
                        bundle = rn.load_bundle(session, args)
                        args.no_avoid = True
                        with self.assertRaises(SystemExit):
                            rn.load_bundle(session, args)
                    self.assertEqual(len(bundle['mapped_obstacles']), 1)
                    np.testing.assert_array_equal(bundle['field'].free, known_free)
                    np.testing.assert_array_equal(bundle['fixed_field'].free, free)
                if name == 'static box':
                    path, _ = rl.load_global_path(self.directory / 'global_path.npz')
                    blocked = official_map.path_problem(seed, field, start, inside, turns)
                    self.assertEqual(blocked, 'the official route leaves known free space')
                    self.assertGreaterEqual(field.clearance_pts(path['path_xy']).min(), .15)

    def test_official_planning_filters_only_small_isolated_occupied_components(self):
        free = np.ones((40, 40), dtype=bool)
        free[[0, -1], :] = False
        free[:, [0, -1]] = False
        free[3, 3] = False
        free[5:7, 6:10] = False
        free[8:11, 8:11] = False
        free[1, 20] = False
        free[15, 15:17] = False
        occupied = ~free
        occupied[15, 16] = False
        raw = rl.WallField(free, .05, (-1., -1.), max_dist=1.)
        inner_point = rl.pixel_to_world(3, 3, *official_map._geometry(raw))
        planning, report = official_map.ignore_small_occupied_islands(raw, occupied, inner_point)
        expected = free.copy()
        expected[5:7, 6:10] = True
        np.testing.assert_array_equal(planning.free, expected)
        np.testing.assert_array_equal(raw.free, free)
        self.assertEqual(len(report), 1)
        self.assertAlmostEqual(report[0]['area_m2'], .02)
        np.testing.assert_allclose(report[0]['xy_m'], [-.6, .7])

    def test_official_offset_tapers_on_both_sides_of_the_lap_boundary(self):
        grid = -5.5 + (np.arange(220) + .5) * .05
        x, y = np.meshgrid(grid, -grid)
        radius = np.hypot(x, y)
        free = (radius > 2.95) & (radius < 4.15)
        box = (abs(x - 3.55) < .15) & (abs(y) < .15)
        angle = np.linspace(0, 2 * np.pi, 450, endpoint=False)
        loop = 3.55 * np.stack([np.cos(angle), np.sin(angle)], axis=1)
        limits = {'body_length': .322, 'body_width': .220, 'body_clear_min': .07,
                  'path_clear_min': .15}
        origin = (-5.5, -5.5, 0.)
        clear = rl.WallField(free, .05, origin)
        self.assertFalse(official_map.local_offset_weights(loop, clear, limits, .205).any())
        blocked = rl.WallField(free & ~box, .05, origin)
        weights = official_map.local_offset_weights(loop, blocked, limits, .205)
        np.testing.assert_array_equal(weights[[0, 1, -1]], 1.)
        self.assertTrue(0. < weights[15] < 1.)
        self.assertTrue(0. < weights[-15] < 1.)
        np.testing.assert_array_equal(weights[40:-40], 0.)

    def test_official_rectangle_keeps_lap_time_with_specks_and_clearance_at_a_box(self):
        origin = (-7., -5., 0.)
        resolution = .05
        x, y = np.meshgrid(origin[0] + (np.arange(280) + .5) * resolution,
                           5. - (np.arange(200) + .5) * resolution)
        free = (abs(x) < 6.) & (abs(y) < 4.) & ((abs(x) > 4.8) | (abs(y) > 2.8))

        def square(cx, cy, side):
            return (abs(x - cx) < side / 2) & (abs(y - cy) < side / 2)

        spot = square(0., 3.4, .1)
        box = square(0., 3.4, .3)
        spots = spot | square(1.5, -3.4, .1) | square(5.4, -1., .1)
        baseline = None
        passing_counts = []
        for name, mask, ignored in [('clean', free, 0), ('spot', free & ~spot, 1),
                                    ('box', free & ~box, 0), ('spots', free & ~spots, 3)]:
            with self.subTest(name=name):
                self.write_official_map(mask * 255, origin)
                map_bytes = (self.directory / 'map.pgm').read_bytes()
                args = self.official_command('--official-start', '5.4', '0', str(np.pi / 2))
                result = subprocess.run(args, cwd=str(RACE.parents[1]),
                                        env={**os.environ, 'PYTHONPATH': str(RACE)},
                                        capture_output=True, text=True, timeout=45)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                ms.require_ready(self.directory)
                self.assertEqual((self.directory / 'map.pgm').read_bytes(), map_bytes)
                report = json.loads((Path(self.tmp.name) / 'logs/precompute_real.json').read_text())
                self.assertEqual(report['ignored_occupied_island_count'], ignored)
                passing = [c['score']['est'] for c in report['candidates'] if not c['fails']]
                passing_counts.append(len(passing))
                self.assertAlmostEqual(report['ideal_lap_s'], min(passing))
                metrics = np.array([report['length_m'], report['ideal_lap_s']])
                if name == 'clean':
                    baseline = metrics
                elif ignored:
                    np.testing.assert_allclose(metrics, baseline, rtol=.02)
                else:
                    route, _ = rl.load_global_path(self.directory / 'global_path.npz')
                    field = rl.WallField(mask, resolution, origin)
                    limits = report['limits']
                    body = rl.body_clearances(field, route['path_xy'], route['path_heading'],
                                              limits['body_length'], limits['body_width'])
                    self.assertGreaterEqual(body.min(), limits['body_clear_min'])
                    self.assertGreaterEqual(field.clearance_pts(route['path_xy']).min(),
                                            limits['path_clear_min'])
        self.assertGreater(max(passing_counts), 1)

    def test_official_map_rejects_fork_figure_eight_and_large_unknown_hole(self):
        grid = -5.5 + (np.arange(220) + .5) * .05
        x, y = np.meshgrid(grid, grid)
        radius = np.hypot(x, y)
        ring = (radius > 2.95) & (radius < 4.15)
        fork = ring | ((abs(x) < .45) & (abs(y) < 3.65))
        figure_eight = ((abs(y) < 1.9) & (abs(x) < 4.2)
                        & (np.hypot(x - 1.85, y) > 1.15)
                        & (np.hypot(x + 1.85, y) > 1.15))
        start = (3.55, 0., np.pi / 2)
        origin = (-5.5, -5.5, 0.)
        for free in (fork, figure_eight):
            with self.assertRaisesRegex(ValueError, 'single inner boundary'):
                official_map.center_loop(rl.WallField(free, .05, origin), ~free, start)
        unknown = (abs(x) < .2) & (abs(y - 3.55) < .2)
        with self.assertRaisesRegex(ValueError, 'larger than the vehicle footprint'):
            official_map.center_loop(rl.WallField(ring & ~unknown, .05, origin), ~ring, start)

    def test_official_map_still_requires_clearance_pass(self):
        grid = -4 + (np.arange(160) + .5) * .05
        radius = np.hypot(grid[:, None], grid[None, :])
        result = self.build_official((radius > 1.875) & (radius < 2.125))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('clearance', result.stdout)
        self.assertIn('Driving requires PASS.', result.stdout)
        self.assertEqual(ms.read(self.directory)['verdict'], 'WARN')
        with self.assertRaises(RuntimeError):
            ms.require_ready(self.directory)


if __name__ == '__main__':
    unittest.main()
