#!/usr/bin/env python3
"""A stopped car must say which check refused the forward recovery."""
from pathlib import Path
import sys
import types
import unittest

import numpy as np

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag')]
import race_node_real as rn
import frenet_planner as fp


class Row(unittest.TestCase):
    def node(self, **kw):
        n = types.SimpleNamespace(rejoin_state='off', rejoin_armed=True, rejoin_creep=False,
                                  rejoin_target=None)
        for k, v in kw.items():
            setattr(n, k, v)
        return n

    def test_every_rejoin_row_value(self):
        row = rn.RaceNodeReal.rejoin_row
        self.assertEqual(row(self.node()), 'off')
        self.assertEqual(row(self.node(rejoin_armed=False)), 'unarmed')
        self.assertEqual(row(self.node(rejoin_state='forward')), 'no_target')
        self.assertEqual(row(self.node(rejoin_state='forward', rejoin_target=(1.0, 2.0))),
                         'forward')
        self.assertEqual(row(self.node(rejoin_state='forward', rejoin_creep=True)), 'creep')

    def test_the_column_is_in_both_csv_layouts(self):
        self.assertIn('rejoin', rn.CSV_COLS)
        self.assertIn('rejoin', rn.SLIM_COLS)


class StatusLine(unittest.TestCase):
    def line(self, why, blocked):
        n = types.SimpleNamespace(rejoin_why=why, rejoin_blocked_s_max=blocked)
        return rn.RaceNodeReal.rejoin_status(n)

    def test_quiet_when_nothing_was_refused(self):
        self.assertEqual(self.line({'wall_cell': 0}, 0.0), '')

    def test_the_three_biggest_reasons_and_the_longest_block(self):
        line = self.line({'wall_cell': 12, 'behind': 3, 'kappa': 40, 'path_clear': 1,
                          'future_clear': 0}, 7.25)
        self.assertIn('kappa 40', line)
        self.assertIn('wall_cell 12', line)
        self.assertIn('behind 3', line)
        self.assertNotIn('path_clear', line)
        self.assertIn('7.2 s', line)
        self.assertEqual(len(line.splitlines()), 1)


class Counters(unittest.TestCase):
    src = (RACE / 'race_node_real.py').read_text()

    def test_each_reject_branch_counts_its_own_reason(self):
        for key in ('wall_cell', 'behind', 'kappa', 'path_clear', 'future_clear', 'budget'):
            self.assertIn("rejoin_why_add(self, '%s')" % key, self.src)

    def test_the_report_carries_the_tally(self):
        for key in ("'why': dict(getattr(node, 'rejoin_why', {}))",
                    "'blocked_s_max'", "'state': getattr(node, 'rejoin_state', 'off')"):
            self.assertIn(key, self.src)


class CounterHelper(unittest.TestCase):
    def test_it_creates_the_tally_on_a_bare_object(self):
        n = types.SimpleNamespace()
        rn.rejoin_why_add(n, 'kappa')
        rn.rejoin_why_add(n, 'kappa')
        self.assertEqual(n.rejoin_why, {'kappa': 2})

    def test_it_never_raises_on_an_object_that_refuses_attributes(self):
        class Closed:
            __slots__ = ()
        rn.rejoin_why_add(Closed(), 'kappa')


class PlannerHoldReason(unittest.TestCase):
    def test_a_hold_counts_the_reason_it_printed(self):
        pl = fp.FrenetPlanner.__new__(fp.FrenetPlanner)
        pl.relax_stats = {}
        idxs = np.arange(4)
        info = []
        fp.FrenetPlanner._hold(pl, idxs, info, 'no_candidate_geometry')
        self.assertEqual(pl.relax_stats['hold_no_candidate_geometry'], 1)
        self.assertEqual(pl.relax_stats['no_feasible_plan'], 1)
        self.assertEqual(info[0]['reason'], 'no_candidate_geometry')


if __name__ == '__main__':
    unittest.main()
