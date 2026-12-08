#!/usr/bin/env python3
"""Fresh temporary artifacts only; no ROS nodes, existing maps or driving."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np

RACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACE))
sys.path.insert(0, str(RACE.parent / 'launch'))
import map_session as ms
import limo_ops as lo
import racelib as rl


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

    def build_official(self, free, yaw=1.5707963267948966):
        self.directory.mkdir(exist_ok=True)
        rl.save_pgm(self.directory / 'map.pgm', free * 255)
        (self.directory / 'map.yaml').write_text(
            'image: map.pgm\nresolution: 0.05\norigin: [-4,-4,0]\n')
        code = ('import precompute_real\n'
                'precompute_real.MAPS_DIR = %r\n'
                'raise SystemExit(precompute_real.main())\n' % self.tmp.name)
        return subprocess.run(
            [sys.executable, '-c', code, '--model', 'PRO', '--fast',
             '--map-name', self.directory.name, '--official-start', '2', '0', str(yaw),
             '--logdir', str(Path(self.tmp.name) / 'logs')],
            cwd=str(RACE.parents[1]), env={**os.environ, 'PYTHONPATH': str(RACE)},
            capture_output=True, text=True, timeout=20)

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

    def test_official_map_still_requires_clearance_pass(self):
        grid = -4 + (np.arange(160) + .5) * .05
        radius = np.hypot(grid[:, None], grid[None, :])
        result = self.build_official((radius > 1.875) & (radius < 2.125))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('clearance', result.stdout)
        self.assertEqual(ms.read(self.directory)['verdict'], 'WARN')
        with self.assertRaises(RuntimeError):
            ms.require_ready(self.directory)


if __name__ == '__main__':
    unittest.main()
