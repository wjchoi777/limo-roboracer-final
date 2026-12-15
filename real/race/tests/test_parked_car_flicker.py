#!/usr/bin/env python3
"""A parked rival must stay parked: lidar jitter on its outline is not motion."""
from pathlib import Path
import sys
import unittest

import numpy as np

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag')]
import obstacles as ob


class StoppedCarDoesNotFlicker(unittest.TestCase):
    def cfg(self, rest=True):
        import yaml as _y
        c = dict(_y.safe_load((Path(__file__).resolve().parents[2] / 'config/robot.yaml')
                              .read_text())['race']['obs2']['track'])
        if not rest:
            c.pop('rest_disp_m', None)
        return c

    @staticmethod
    def cl(x, y):
        return {'centre': np.array([x, y]), 'lo': np.array([x - .3, y - .2]),
                'hi': np.array([x + .3, y + .2]), 'n': 20}

    def drive_then_stop(self, cfg, noise, seed=1, still=300):
        rng = np.random.default_rng(seed)
        tr = ob.Track(self.cl(0, 0), 0.0, cfg)
        t, x = 0.0, 0.0
        for _ in range(30):
            t += 0.1
            x += 0.06
            tr.predict(0.1, cfg)
            tr.update(self.cl(x, 0), t, cfg)
        self.assertFalse(tr.static)
        longest = 0.0
        for _ in range(still):
            t += 0.1
            tr.predict(0.1, cfg)
            j = rng.normal(0, noise, 2)
            tr.update(self.cl(x + j[0], j[1]), t, cfg)
            if tr.static and tr.slow_since is not None:
                longest = max(longest, t - tr.slow_since)
        return tr, t, x, rng, longest

    def test_a_jittering_parked_car_is_counted_as_stopped_long_enough(self):
        for noise in (0.02, 0.04, 0.06):
            tr, *_, longest = self.drive_then_stop(self.cfg(), noise)
            if noise <= 0.04:
                self.assertTrue(tr.static, noise)
            self.assertGreater(longest, 20.0, noise)

    def test_the_old_rule_flickers_on_the_same_data(self):
        tr, *_, longest = self.drive_then_stop(self.cfg(rest=False), 0.04)
        self.assertLess(longest, 5.0)

    def test_a_parked_car_that_drives_off_is_dynamic_within_a_second(self):
        cfg = self.cfg()
        tr, t, x, rng, _ = self.drive_then_stop(cfg, 0.04, still=60)
        t0 = t
        seen = None
        for _ in range(30):
            t += 0.1
            x += 0.03
            tr.predict(0.1, cfg)
            j = rng.normal(0, 0.04, 2)
            tr.update(self.cl(x + j[0], j[1]), t, cfg)
            if not tr.static and seen is None:
                seen = t - t0
        self.assertIsNotNone(seen)
        self.assertLessEqual(seen, 1.0)


    def still_box(self, cfg, noise, n=300, seed=3):
        rng = np.random.default_rng(seed)
        tr = ob.Track(self.cl(0, 0), 0.0, cfg)
        t = 0.0
        hints = 0
        for _ in range(n):
            t += 0.1
            tr.predict(0.1, cfg)
            j = rng.normal(0, noise, 2)
            tr.update(self.cl(j[0], j[1]), t, cfg)
            hints += int(tr.motion_hint)
        return tr, t, rng, hints

    def test_a_jittering_box_never_reaches_the_moving_car_guard(self):
        for noise in (0.02, 0.04, 0.06):
            _, _, _, hints = self.still_box(self.cfg(), noise)
            self.assertEqual(hints, 0, noise)

    def test_the_old_rule_lets_the_same_box_into_the_guard(self):
        _, _, _, hints = self.still_box(self.cfg(rest=False), 0.06)
        self.assertGreater(hints, 0)

    def test_a_parked_car_that_drives_off_is_still_flagged_fast(self):
        cfg = self.cfg()
        tr, t, x, rng, _ = self.drive_then_stop(cfg, 0.04, still=60)
        t0 = t
        seen = None
        for _ in range(30):
            t += 0.1
            x += 0.05
            tr.predict(0.1, cfg)
            j = rng.normal(0, 0.04, 2)
            tr.update(self.cl(x + j[0], j[1]), t, cfg)
            if tr.motion_hint and seen is None:
                seen = t - t0
        self.assertIsNotNone(seen)
        self.assertLessEqual(seen, 0.8)

    def test_a_slow_rival_stays_dynamic_the_whole_way(self):
        cfg = self.cfg()
        for speed in (0.15, 0.2, 0.3):
            rng = np.random.default_rng(5)
            tr = ob.Track(self.cl(0, 0), 0.0, cfg)
            t, x = 0.0, 0.0
            static_after = 0
            for k in range(100):
                t += 0.1
                x += speed * 0.1
                tr.predict(0.1, cfg)
                j = rng.normal(0, 0.02, 2)
                tr.update(self.cl(x + j[0], j[1]), t, cfg)
                if k > 30:
                    static_after += int(tr.static)
            self.assertEqual(static_after, 0, speed)

if __name__ == '__main__':
    unittest.main()
