#!/usr/bin/env python3
import math
import json
from pathlib import Path
import sys
import unittest
import types
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import obstacles as ob
import racelib as rl
from collision import rectangle_distance


def cluster(x, y=0.):
    return dict(centre=np.array([x, y]), lo=np.array([x-.15,y-.15]),
                hi=np.array([x+.15,y+.15]), n=10)


class TrackingCollisionTests(unittest.TestCase):
    def tracker(self):
        t = ob.Tracker({'confirm_hits': 1})
        t.step([cluster(1.)], 0.)
        tr = t.tracks[0]
        tr.confirmed = True
        return t

    def test_static_occlusion_does_not_advect_a_remembered_box(self):
        t = self.tracker()
        t.tracks[0].x[2] = .3
        before = t.tracks[0].pos().copy()
        for now in np.arange(.1, 10., .1):
            t.step([], float(now))
        np.testing.assert_allclose(t.tracks[0].pos(), before)

    def test_dynamic_prediction_still_moves(self):
        t = self.tracker()
        t.tracks[0].static = False
        t.tracks[0].x[2] = .3
        t.step([], .5)
        self.assertAlmostEqual(t.tracks[0].pos()[0], 1.15)

    def test_visible_free_requires_two_scans(self):
        t = self.tracker()
        angles = np.linspace(-1., 1., 101)
        ranges = np.full(101, 3.)
        t.step([], .1)
        args = ((0.,0.,0.), angles, ranges, .1, 8.)
        self.assertEqual(t.clear_visible_free(*args, .1), 0)
        t.step([], .2)
        self.assertEqual(t.clear_visible_free(*args, .2), 1)
        self.assertEqual(t.tracks, [])

    def test_occlusion_missing_beams_and_near_returns_do_not_clear(self):
        for value in (.5, 1., float('inf'), float('nan')):
            t = self.tracker()
            for now in (.1, .2, .3):
                t.step([], now)
                self.assertEqual(t.clear_visible_free((0.,0.,0.), np.linspace(-1.,1.,101),
                                  np.full(101,value), .1, 8., now), 0)
            self.assertEqual(len(t.tracks), 1)

    def test_confirmed_static_obstacle_survives_expiration_and_partial_visibility(self):
        tracker = self.tracker()
        pose = (0., 0., 0.)
        full = np.linspace(-1., 1., 201)
        partial = full[105:]
        for now in (25.1, 30.):
            tracker.step([], now)
            self.assertEqual(tracker.clear_visible_free(pose, partial, np.full(len(partial), 4.),
                                                        .05, 8., now), 0)
            self.assertEqual(len(tracker.confirmed_tracks()), 1)
        for now, removed in ((30.1, 0), (30.2, 1)):
            tracker.step([], now)
            self.assertEqual(tracker.clear_visible_free(pose, full, np.full(len(full), 4.),
                                                        .05, 8., now), removed)

    def test_fresh_association_cannot_be_removed_by_free_evidence(self):
        t = self.tracker()
        for now in (.1,.2,.3):
            t.step([cluster(1.)], now)
            self.assertEqual(t.clear_visible_free((0.,0.,0.), np.linspace(-1.,1.,101),
                              np.full(101,3.), .1, 8., now), 0)

    def test_mapped_obstacle_persists_until_seen_free_and_can_return(self):
        memory = ob.MappedObstacles([(1., 0., .1, .1)], .05)
        angles = np.linspace(-1., 1., 101)
        empty = np.empty((0, 2))

        def update(ranges, returns=empty, bearings=angles):
            return memory.update((0., 0., 0.), bearings, ranges, .1, 8., returns,
                                 padding=.2, max_distance=4.)

        for value in (float('inf'), .5):
            for _ in range(3):
                self.assertGreater(len(update(np.full(101, value))), 0)
        partial = angles[52:]
        for _ in range(3):
            self.assertGreater(len(update(np.full(len(partial), 3.), bearings=partial)), 0)
        self.assertGreater(len(update(np.full(101, 3.))), 0)
        self.assertEqual(len(update(np.full(101, 3.))), 0)
        self.assertGreater(len(update(np.full(101, .96), np.array([[.96, 0.]]))), 0)

    def test_mapped_obstacle_reappears_from_sparse_returns_outside_original_cells(self):
        memory = ob.MappedObstacles([(2., 0., .1, .1)], .05)
        angles = np.linspace(-1., 1., 201)
        clear = np.full(len(angles), 4.)
        empty = np.empty((0, 2))

        def update(ranges, returns=empty, obstacle_returns=empty):
            return memory.update((0., 0., 0.), angles, ranges, .05, 8., returns,
                                 padding=.2, max_distance=4., obstacle_returns=obstacle_returns)

        self.assertGreater(len(update(clear)), 0)
        self.assertEqual(len(update(clear)), 0)
        points = np.array([[1.9, -.02], [1.9, 0.], [1.9, .02]])
        ranges = clear.copy()
        ranges[99:102] = 1.9
        self.assertEqual(ob.cluster_points(points, .05, 1, 4), [])
        self.assertEqual(len(update(ranges, points)), 0)
        active = update(ranges, points, points)
        np.testing.assert_array_equal(active[-3:], points)
        np.testing.assert_array_equal(update(np.full(len(angles), 1.0))[-3:], points)
        self.assertGreater(len(update(clear)), 0)
        self.assertEqual(len(update(clear)), 0)

    def test_mover_has_a_safety_hypothesis_before_static_displacement_gate(self):
        t=ob.Tracker({})
        for i in range(7):t.step([cluster(.5,.4-.03*i)],i*.1)
        tr=t.tracks[0]
        self.assertTrue(tr.static)
        self.assertLess(tr.displacement,.3)
        self.assertTrue(tr.motion_hint)
        factory=lambda speed:[[(float(t),speed*float(t),0.,0.) for t in np.linspace(0.,2.,41)]]
        from test_safety import circle_path
        guard=ob.DynamicGuard(circle_path(),{},{'length':.2,'width':.2})
        result=guard.assess_motion(factory,.5,t.tracks)
        self.assertIsNotNone(result['track_id'])
        self.assertLess(result['speed_cap'],.5)
        t.step([],1.2)
        self.assertFalse(t.tracks[0].motion_hint)

    def test_small_static_centroid_jitter_does_not_create_motion_hypotheses(self):
        t=ob.Tracker({})
        for i in range(30):
            t.step([cluster(1.+.005*(-1)**i)],i*.1)
            self.assertFalse(t.tracks[0].motion_hint)

    def test_box_distance_including_containment_edge_crossing_and_rotation(self):
        a = (0.,0.,0.,2.,1.)
        self.assertAlmostEqual(rectangle_distance(a, (3.,0.,0.,2.,1.)), 1.)
        self.assertAlmostEqual(rectangle_distance(a, (2.,0.,0.,2.,1.)), 0.)
        self.assertAlmostEqual(rectangle_distance(a, (0.,0.,0.,.2,.2)), 0.)
        self.assertAlmostEqual(rectangle_distance(a, (0.,0.,math.pi/2,2.,1.)), 0.)
        self.assertAlmostEqual(rectangle_distance(a, (3.,2.,0.,2.,1.)), math.sqrt(2))
        for theta in np.linspace(-math.pi,math.pi,17):
            b=(3.*math.cos(theta),3.*math.sin(theta),theta,2.,1.)
            ar=(0.,0.,theta,2.,1.)
            self.assertAlmostEqual(rectangle_distance(ar,b), 1., places=10)
            self.assertAlmostEqual(rectangle_distance(ar,b),rectangle_distance(b,ar))


class RolloutRuntimeTests(unittest.TestCase):
    def test_scalar_guard_matches_reference_through_wrap_caps_and_gain_changes(self):
        from test_safety import circle_path,make_checker
        path=circle_path();checker=make_checker(path)
        for idx in (0,400,798):
            pose=(*path['path_xy'][idx],float(path['path_heading'][idx]))
            for speed in (0.,.2,.8):
                for offset in (np.zeros(800),np.full(800,.3)):
                    for avoiding in (False,True):
                        for target in (None,.1,.7):
                            kw=dict(horizon=2.,start_idx=idx,v_target=target,accel=.6,
                                    initial_lat_i=.1,lookahead_speed=.5,avoiding=avoiding)
                            for horizon in (2.,9.):
                                kw['horizon']=horizon
                                np.testing.assert_allclose(
                                    checker.rollout(pose,speed,-.4,offset,**kw),
                                    checker.rollout_fast(pose,speed,-.4,offset,**kw),rtol=0.,atol=1e-12)
        import time
        self.assertIsNone(checker.rollout_fast(pose,.5,0.,offset,deadline=time.monotonic()-1))


class TimeAwareDynamicTests(unittest.TestCase):
    def guard(self):
        from test_safety import circle_path
        return ob.DynamicGuard(circle_path(), {}, {'length':.2,'width':.2})

    def track(self, x, y, vx, vy, radius=.1):
        return types.SimpleNamespace(confirmed=True,static=False,id=1,kind='obstacle-sized',
                                     pos=lambda:np.array([x,y]),vel=lambda:np.array([vx,vy]),
                                     radius=lambda:radius)

    def factory(self, speed):
        return [[(float(t),speed*float(t),0.,0.) for t in np.linspace(0.,2.,41)]]

    def test_departed_crossing_position_is_not_an_immovable_wall(self):
        result=self.guard().assess_motion(self.factory,.5,[self.track(.5,0.,0.,1.)])
        self.assertEqual(result['action'],'none')
        self.assertIsNone(result['speed_cap'])

    def test_crossing_conflict_selects_a_safe_lower_speed(self):
        result=self.guard().assess_motion(self.factory,.5,[self.track(.5,1.,0.,-1.)])
        self.assertGreater(result['speed_cap'],0.)
        self.assertLess(result['speed_cap'],.5)

    def test_following_cannot_override_predicted_contact(self):
        result=self.guard().assess_motion(self.factory,.8,[self.track(.7,0.,.2,0.)])
        self.assertLessEqual(result['speed_cap'],.2)
        self.assertEqual(result['action'],'slow')

    def test_a_safe_fast_crossing_does_not_certify_the_slower_command(self):
        obstacle=np.array([[.5,.8,0.,-.4,.1]])
        fast=self.factory(.8)[0];slow=self.factory(.2)[0]
        self.assertTrue(ob.moving_trajectory_safety(fast,obstacle,.2,.2,.18)[0])
        self.assertFalse(ob.moving_trajectory_safety(slow,obstacle,.2,.2,.18)[0])
        result=self.guard().assess_motion(self.factory,.2,[self.track(.5,.8,0.,-.4)])
        self.assertIsNotNone(result['speed_cap'])
        self.assertLess(result['speed_cap'],.2)

    def test_current_contact_never_forces_creep(self):
        result=self.guard().assess_motion(self.factory,.8,[self.track(.05,0.,0.,0.,.2)])
        self.assertEqual(result['action'],'stop')
        self.assertEqual(result['speed_cap'],0.)
        import race_node_real as rn
        from test_safety import base_state
        speed,why=rn.decide_speed(base_state(dyn_action='stop',dyn_cap=0.,dyn_verified=True,
                                             dyn_held_s=100.,dyn_min_clear=.3))
        self.assertEqual(speed,0.)
        self.assertIn('dynamic_stop',why)

    def test_minimum_speed_and_gain_cannot_exceed_a_safety_cap(self):
        import race_node_real as rn
        from test_safety import base_state
        self.assertLessEqual(rn.decide_speed(base_state(dyn_cap=.05))[0],.05)
        self.assertLessEqual(rn.decide_speed(base_state(plan_cap=.05,v_gain=2.))[0],.05)
        self.assertLessEqual(rn.decide_speed(base_state(v_gain=2.))[0],.8)


if __name__ == '__main__':
    unittest.main()
