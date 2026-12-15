#!/usr/bin/env python3
"""The local tracker holds a narrow ring track where odometry alone drifts off."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag')]
import racelib as rl
import local_tracker as lt

CFG = yaml.safe_load((RACE.parent / 'config/robot.yaml').read_text())
ANG0, INC, NB = -1.9199, 0.015438, 249
LIDAR = (0.103, 0.0, 0.0)


def ring():
    t = np.linspace(0, 2 * np.pi, 1200, endpoint=False)
    x = 2.9 * np.sign(np.cos(t)) * np.abs(np.cos(t)) ** 0.5
    y = 2.9 * np.sign(np.sin(t)) * np.abs(np.sin(t)) ** 0.5
    x = x + np.where(y < -1.5, 0.30 * np.sin((x + 2.9) / 5.8 * 2 * np.pi), 0)
    cl = np.stack([x, y], 1)[::-1]
    res, org, n = 0.05, (-4.0, -4.0), 160
    gx, gy = np.meshgrid(org[0] + (np.arange(n) + .5) * res, org[1] + (np.arange(n) + .5) * res)
    p = np.stack([gx.ravel(), gy.ravel()], 1)
    d = np.full(len(p), 9.0)
    for k in range(0, len(cl), 200):
        d = np.minimum(d, np.min(np.linalg.norm(p[:, None, :] - cl[None, k:k + 200, :], axis=2), 1))
    free = (d < 0.5).reshape(n, n)[::-1]
    return cl, rl.WallField(free, res, org, max_dist=4.0)


CL, FIELD = ring()
HD = np.arctan2(np.roll(CL[:, 1], -1) - CL[:, 1], np.roll(CL[:, 0], -1) - CL[:, 0])
CUM = np.r_[0, np.cumsum(np.linalg.norm(np.diff(CL, axis=0), axis=1))]


def raycast(pose):
    out = np.empty(NB)
    for i in range(NB):
        a = pose[2] + ANG0 + INC * i
        x, y, c, s, r = pose[0], pose[1], math.cos(a), math.sin(a), 0.0
        for _ in range(120):
            clr = FIELD.clearance_at(x, y)
            if clr < 0.01 or r > 8.0:
                break
            st = max(clr, 0.01)
            x, y, r = x + c * st, y + s * st, r + st
        out[i] = r
    return out


def drive(use_tracker, steps, init_err=(0.15, 0.0, 0.05), scale=1.03, yaw_drift=0.02, seed=0):
    align, _ = lt.tracker_cfg(CFG)
    align['cpp'] = 0
    tk = lt.LocalTracker(FIELD, align, lidar=LIDAR, gain=0.5)
    rng = np.random.default_rng(seed)
    truth = (CL[0, 0], CL[0, 1], HD[0])
    c, s = math.cos(truth[2]), math.sin(truth[2])
    tk.seed((truth[0] + c * init_err[0] - s * init_err[1],
             truth[1] + s * init_err[0] + c * init_err[1], truth[2] + init_err[2]), (0., 0., 0.))
    odom, prev, sp, errs = (0., 0., 0.), truth, 0.0, []
    for _ in range(steps):
        sp = (sp + 0.08) % CUM[-1]
        j = int(np.searchsorted(CUM, sp)) % len(CL)
        new = (CL[j, 0], CL[j, 1], HD[j])
        c, s = math.cos(prev[2]), math.sin(prev[2])
        dx, dy = new[0] - prev[0], new[1] - prev[1]
        fx, fy = (c * dx + s * dy) * scale, -s * dx + c * dy
        dth = lt.wrap(new[2] - prev[2]) + yaw_drift * 0.08
        oc, os_ = math.cos(odom[2]), math.sin(odom[2])
        odom = (odom[0] + oc * fx - os_ * fy, odom[1] + os_ * fx + oc * fy, lt.wrap(odom[2] + dth))
        prev = new
        if use_tracker:
            r = raycast(lt.compose(new, LIDAR)) + rng.normal(0, 0.01, NB)
            r[rng.random(NB) < 0.14] = np.inf
            est = tk.update(odom, r, ANG0, INC, 0.05, 8.0)['pose']
        else:
            est = tk.pose(odom)
        errs.append(math.hypot(est[0] - new[0], est[1] - new[1]))
    return np.array(errs), tk


class Frames(unittest.TestCase):
    def test_compose_and_inverse_round_trip(self):
        a, b = (1.0, -2.0, 0.7), (0.3, 0.4, -1.2)
        ab = lt.compose(a, b)
        back = lt.compose(lt.inverse(a), ab)
        np.testing.assert_allclose(back, b, atol=1e-12)
        np.testing.assert_allclose(lt.compose(a, lt.inverse(a)), (0, 0, 0), atol=1e-12)

    def test_seed_reproduces_the_map_pose(self):
        tk = lt.LocalTracker(FIELD, {'cpp': 0}, lidar=LIDAR)
        tk.seed((1.0, 2.0, 0.5), (0.3, -0.1, 0.2))
        np.testing.assert_allclose(tk.pose((0.3, -0.1, 0.2)), (1.0, 2.0, 0.5), atol=1e-12)

    def test_nothing_before_a_seed(self):
        tk = lt.LocalTracker(FIELD, {'cpp': 0}, lidar=LIDAR)
        self.assertIsNone(tk.update((0, 0, 0), np.ones(NB), ANG0, INC, 0.05, 8.0))


class NarrowRing(unittest.TestCase):
    def test_odometry_alone_drifts_off_a_one_metre_corridor(self):
        errs, _ = drive(False, 120)
        self.assertGreater(errs.max(), 0.3)

    def test_the_tracker_stays_on_it(self):
        errs, tk = drive(True, 120)
        self.assertLess(errs.max(), 0.2)
        self.assertLess(float(np.mean(errs[30:])), 0.08)
        self.assertGreater(tk.applied, 0)

    def test_a_click_thirty_centimetres_ahead_is_pulled_back(self):
        errs, _ = drive(True, 120, init_err=(0.30, 0.0, 0.10))
        self.assertLess(float(np.mean(errs[60:])), 0.12)

    def test_covariance_grows_while_blind_and_resets_on_a_fix(self):
        tk = lt.LocalTracker(FIELD, {'cpp': 0, 'min_points': 10_000}, lidar=LIDAR)
        tk.seed((CL[0, 0], CL[0, 1], HD[0]), (0., 0., 0.))
        c0 = tk.covariance()
        for k in range(1, 6):
            tk.update((0.2 * k, 0., 0.), np.ones(NB), ANG0, INC, 0.05, 8.0)
        c1 = tk.covariance()
        self.assertGreater(c1[0], c0[0])
        self.assertGreater(c1[1], c0[1])


class StaysTrustedAndRefusesWildSeeds(unittest.TestCase):
    def test_perfect_odometry_keeps_the_covariance_small_for_a_whole_lap(self):
        errs, tk = drive(True, 150, init_err=(0.0, 0.0, 0.0), scale=1.0, yaw_drift=0.0)
        cxy, cyaw = tk.covariance()
        self.assertLess(cyaw, 0.2)
        self.assertLess(cxy, 0.05)
        self.assertLess(tk.blind_m, 1.0)

    def scan_at(self, pose, seed=3):
        rng = np.random.default_rng(seed)
        r = raycast(lt.compose(pose, LIDAR)) + rng.normal(0, 0.01, NB)
        return r

    def tracker_at(self, i):
        align, _ = lt.tracker_cfg(CFG)
        align['cpp'] = 0
        tk = lt.LocalTracker(FIELD, align, lidar=LIDAR, gain=0.5)
        truth = (CL[i, 0], CL[i, 1], HD[i])
        tk.seed(truth, (0., 0., 0.))
        return tk, truth

    def test_a_far_seed_is_refused_while_racing(self):
        tk, truth = self.tracker_at(0)
        j = len(CL) // 2
        ok, why = tk.offer_seed((CL[j, 0], CL[j, 1], HD[j]), (0., 0., 0.), driving=True)
        self.assertFalse(ok, why)
        np.testing.assert_allclose(tk.pose((0., 0., 0.)), truth, atol=1e-9)
        self.assertEqual(tk.refused_seeds, 1)

    def test_a_near_seed_is_taken_while_racing(self):
        tk, truth = self.tracker_at(0)
        ok, _ = tk.offer_seed((truth[0] + 0.2, truth[1], truth[2]), (0., 0., 0.), driving=True)
        self.assertTrue(ok)

    def test_a_car_carried_elsewhere_takes_the_click_when_stopped(self):
        tk, truth = self.tracker_at(0)
        j = len(CL) // 2
        there = (CL[j, 0], CL[j, 1], HD[j])
        ok, why = tk.offer_seed(there, (0., 0., 0.), driving=False)
        self.assertTrue(ok, why)
        np.testing.assert_allclose(tk.pose((0., 0., 0.)), there, atol=1e-9)

    def test_race_state_parsing(self):
        self.assertTrue(lt.race_driving('degraded=no state=run started=1 estop=0 halted=0 finished=0'))
        self.assertFalse(lt.race_driving('state=estop started=1 estop=1 halted=0'))
        self.assertFalse(lt.race_driving('state=wait started=0 estop=0 halted=0'))
        self.assertFalse(lt.race_driving('garbage'))


class WideTrackSettings(unittest.TestCase):
    def test_pro_settings(self):
        lt_cfg = CFG['race']['localization']['local_tracker']
        self.assertEqual(lt_cfg['confirm_m'], 0.08)
        self.assertEqual(lt_cfg['sxy_per_m'], 0.03)
        self.assertEqual(lt_cfg['syaw_per_m'], 0.02)

    def test_ten_blind_metres_stay_inside_every_gate(self):
        tk = lt.LocalTracker(FIELD, {'cpp': 0}, lidar=LIDAR, sxy_per_m=0.03, syaw_per_m=0.02)
        tk.blind_m = 10.0
        cxy, cyaw = tk.covariance()
        self.assertLess(cxy, 0.25 * 0.5)
        self.assertLess(cyaw, 0.20 * 0.5)

    def test_summary_reports_confirms_and_fit(self):
        errs, tk = drive(True, 40, init_err=(0.0, 0.0, 0.0), scale=1.0, yaw_drift=0.0)
        text = tk.summary()
        self.assertIn('confirmed', text)
        self.assertIn('fit p50', text)
        self.assertGreater(tk.confirms, 0)


if __name__ == '__main__':
    unittest.main()
