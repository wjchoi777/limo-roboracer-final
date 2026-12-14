#!/usr/bin/env python3
"""The verified re-seed that recovers a covariance-gate stop."""
import math
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag')]
import racelib as rl
import race_node_real as rn
import relocalize as rz
import obstacles as ob

CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())


class Fake:
    align_corrected_pose = rn.RaceNodeReal.align_corrected_pose

    def __init__(self, dx=0.0, dy=0.0, dyaw=0.0, points=120,
                 trans_range=0.20, rot_range=0.18, lidar_x=0.1236):
        self.last_align = {'dx': dx, 'dy': dy, 'dyaw': dyaw, 'points': points}
        self.aligner = types.SimpleNamespace(trans_range=trans_range, rot_range=rot_range)
        self.lidar_x = lidar_x
        self.lidar_y = 0.0


class Correction(unittest.TestCase):
    def test_a_zero_correction_returns_the_same_pose(self):
        p, why = Fake().align_corrected_pose((1.0, 2.0, 0.3))
        for a, b in zip(p, (1.0, 2.0, 0.3)):
            self.assertAlmostEqual(a, b, places=9)
        self.assertIn('dyaw', why)

    def test_a_translation_moves_the_pose_by_the_same_amount(self):
        p, _ = Fake(dx=0.05, dy=-0.03).align_corrected_pose((1.0, 2.0, 0.0))
        self.assertAlmostEqual(p[0], 1.05, places=9)
        self.assertAlmostEqual(p[1], 1.97, places=9)
        self.assertAlmostEqual(p[2], 0.0, places=9)

    def test_a_rotation_turns_about_the_lidar_not_the_axle(self):
        f = Fake(dyaw=0.1)
        p, _ = f.align_corrected_pose((0.0, 0.0, 0.0))
        self.assertAlmostEqual(p[2], 0.1, places=9)
        lx0 = 0.0 + f.lidar_x
        lx1 = p[0] + math.cos(p[2]) * f.lidar_x
        ly1 = p[1] + math.sin(p[2]) * f.lidar_x
        self.assertAlmostEqual(lx1, lx0, places=9)
        self.assertAlmostEqual(ly1, 0.0, places=9)

    def test_a_saturated_translation_is_refused(self):
        p, why = Fake(dx=0.20).align_corrected_pose((0.0, 0.0, 0.0))
        self.assertIsNone(p)
        self.assertIn('saturated', why)

    def test_a_saturated_rotation_is_refused(self):
        p, why = Fake(dyaw=-0.18).align_corrected_pose((0.0, 0.0, 0.0))
        self.assertIsNone(p)
        self.assertIn('saturated', why)

    def test_an_interior_correction_at_the_same_magnitude_is_kept(self):
        p, why = Fake(dx=0.10, dyaw=0.09).align_corrected_pose((0.0, 0.0, 0.0))
        self.assertIsNotNone(p)
        self.assertNotIn('saturated', why)

    def test_no_alignment_result_is_refused(self):
        self.assertIsNone(Fake(points=0).align_corrected_pose((0.0, 0.0, 0.0))[0])

    def test_a_nonfinite_correction_is_refused(self):
        p, why = Fake(dx=float('nan')).align_corrected_pose((0.0, 0.0, 0.0))
        self.assertIsNone(p)
        self.assertIn('nonfinite', why)


class FixBound(unittest.TestCase):
    def bound(self, name):
        rs = yaml.safe_load((RACE.parent / 'config' / name).read_text())
        return rs['race']['localization']['reseed']

    def test_both_configs_bound_how_far_a_recovery_may_move_the_pose(self):
        for name in ('robot.yaml', 'default_LIMO1.yaml'):
            rs = self.bound(name)
            self.assertGreater(float(rs['max_fix_m']), 0.0)
            self.assertGreater(float(rs['max_fix_rad']), 0.0)

    def test_the_bound_is_not_wider_than_the_refine_reach(self):
        cfg = rz.config(CFG['race']['localization']['search'])
        reach_m = sum(float(cfg['refine_lat_m']) * 0.5 ** k
                      for k in range(int(cfg['refine_steps'])))
        reach_r = sum(float(cfg['refine_yaw_rad']) * 0.5 ** k
                      for k in range(int(cfg['refine_steps'])))
        rs = CFG['race']['localization']['reseed']
        self.assertGreaterEqual(float(rs['max_fix_m']), reach_m * 0.9)
        self.assertLess(float(rs['max_fix_m']), 2.0 * reach_m)
        self.assertGreaterEqual(float(rs['max_fix_rad']), reach_r * 0.9)
        self.assertLess(float(rs['max_fix_rad']), 2.0 * reach_r)

    def test_the_refine_cost_limit_is_the_start_gate_limit(self):
        self.assertEqual(rz.config(CFG['race']['localization']['search'])['cost_max_m'],
                         CFG['race']['selfcheck']['match_max_m'])

    def test_refine_can_take_an_in_bounds_candidate_when_the_optimum_is_outside(self):
        def cost(_field, _inside, pose, *_args):
            return math.hypot(pose[0] - 0.21, pose[1] - 0.21) + abs(pose[2] - 0.16)

        cfg = rz.config(CFG['race']['localization']['search'])
        args = (None, None, (0.0, 0.0, 0.0), [], [], (0, 0, 0), cfg)
        with patch.object(rz, 'pose_cost', side_effect=cost):
            outside, _ = rz.refine(*args)
            inside, value = rz.refine(*args, max_shift=0.25, max_turn=0.14)
        self.assertGreater(math.hypot(*outside[:2]), 0.25)
        self.assertLessEqual(math.hypot(*inside[:2]), 0.25)
        self.assertLessEqual(abs(inside[2]), 0.14)
        self.assertLess(value, 0.14)


class SupportedMatch(unittest.TestCase):
    def setUp(self):
        free = np.zeros((180, 180), dtype=bool)
        free[10:170, 10:170] = True
        self.field = rl.WallField(free, 0.05, (0., 0.))
        self.inside = rz.inside_field(self.field, 0.5)
        self.pose = (3., 3., 0.)
        along = np.linspace(1., 6., 40)
        self.east = np.column_stack((np.full(40, 8.475), along))
        self.south = np.column_stack((along, np.full(40, 0.525)))
        self.intrusion = np.column_stack((np.full(50, 1.0), np.linspace(2., 5., 50)))

    def score(self, points):
        rays = points - self.pose[:2]
        return rz.supported_pose_cost(self.field, self.inside, self.pose,
                                      np.linalg.norm(rays, axis=1),
                                      np.arctan2(rays[:, 1], rays[:, 0]), (0., 0., 0.), 0.14)

    def test_two_wall_directions_anchor_pose_despite_an_intrusion(self):
        points = np.vstack((self.east, self.south, self.intrusion))
        self.assertGreater(rz.match_cost(self.field, self.inside, points, .5), .14)
        score, count = self.score(points)
        self.assertLess(score, .08)
        self.assertEqual(count, 80)

    def test_parallel_walls_do_not_anchor_along_track_position(self):
        west = self.east.copy()
        west[:, 0] = 0.525
        self.assertIsNone(self.score(np.vstack((self.east, west, self.intrusion))))

    def test_mostly_unmapped_points_do_not_support_a_pose(self):
        self.assertIsNone(self.score(np.vstack((self.east, self.south,
                                               self.intrusion, self.intrusion))))

    def test_only_extended_surfaces_parallel_to_the_map_are_wall_candidates(self):
        along = np.linspace(2.0, 3.4, 36)
        wall = np.column_stack((along, np.full(len(along), .8)))
        transverse = np.column_stack((np.full(len(along), 3.), along))
        box = ob.box_outline(3., .82, .37, .31)
        for points, expected in ((wall, True), (transverse, False), (box, False)):
            self.assertEqual(bool(ob.observed_wall_returns(points, self.field).any()), expected)
            cluster = dict(points=points, centre=points.mean(axis=0),
                           lo=points.min(axis=0), hi=points.max(axis=0))
            self.assertEqual(ob.observed_wall_fragment(cluster, self.field), expected)


class RecoveryCandidateOrder(unittest.TestCase):
    def test_a_rejected_alignment_can_fall_back_to_a_valid_refinement(self):
        node = types.SimpleNamespace(
            reseed_cfg={'max_fix_m': .25, 'max_fix_rad': .20}, match_max=.14,
            align_corrected_pose=lambda _: ((.277, 0., .09), 'align'),
            refine_corrected_pose=lambda _: ((.18, 0., .06), 'refine'),
            scan_match_cost=lambda _: (.11, 60))
        pose = (0., 0., 0.)
        self.assertEqual(rn.RaceNodeReal.verified_reseed_pose(node, pose),
                         ((.18, 0., .06), 'refine', .11))
        node.scan_match_cost = lambda _: (.174, 60)
        selected, why, score = rn.RaceNodeReal.verified_reseed_pose(node, pose)
        self.assertIsNone(selected)
        self.assertIn('0.25 m', why)
        self.assertEqual(score, .174)


class Cadence(unittest.TestCase):
    def cfg(self):
        return dict(CFG['race']['localization']['reseed'])

    def test_the_shipped_cadence_still_gates_the_attempt(self):
        c = self.cfg()
        self.assertTrue(rn.reseed_due(2.5, 0.01, 5.0, 0, c))
        self.assertFalse(rn.reseed_due(0.5, 0.01, 5.0, 0, c))
        self.assertFalse(rn.reseed_due(2.5, 0.50, 5.0, 0, c))
        self.assertFalse(rn.reseed_due(2.5, 0.01, 0.5, 0, c))
        self.assertFalse(rn.reseed_due(2.5, 0.01, 5.0, 99, c))

    def test_both_configs_cap_the_attempts_at_one_place(self):
        for name in ('robot.yaml', 'default_LIMO1.yaml'):
            c = yaml.safe_load((RACE.parent / 'config' / name).read_text())
            rs = c['race']['localization']['reseed']
            self.assertGreaterEqual(int(rs['max_fail_at_place']), 1)
            self.assertGreater(float(rs['place_tol_m']), 0.0)

    def test_the_gates_the_recovery_must_not_move(self):
        sck = CFG['race']['selfcheck']
        self.assertEqual(sck['cov_xy_max'], 0.25)
        self.assertEqual(sck['cov_yaw_max'], 0.2)
        self.assertEqual(sck['match_max_m'], 0.14)


if __name__ == '__main__':
    unittest.main()
