#!/usr/bin/env python3
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
sys.path.insert(0, RACE)
import obstacles as ob
import racelib as rl
import race_node_real as rn

FAILS = []


def check(name, got, want, tol=1e-9):
    if isinstance(want, bool) or isinstance(got, bool) or want is None or got is None:
        ok = got == want
        print('%-64s got %10s  want %10s  %s'
              % (name, got, want, 'ok' if ok else 'FAIL'))
    else:
        ok = (got == want) if (math.isinf(want) or math.isinf(got)) \
            else abs(got - want) <= tol
        print('%-64s got %10.5f  want %10.5f  %s'
              % (name, got, want, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def t_1_stop_reason_beats_the_speed_floor():
    for reason in ('estop', 'plan_stale', 'blocked', 'dynamic_stop', 'sensor_stale'):
        v = rn.resolve_speed(0.0, 0.1, 1.0, [reason])
        check('stop reason %-14s yields zero output' % reason, v, 0.0)
    v = rn.resolve_speed(0.0, 0.1, 1.0, [])
    check('no stop reason keeps the v_min floor', v, 0.1)
    v = rn.resolve_speed(0.4, 0.1, 1.0, [])
    check('no stop reason passes the planned speed', v, 0.4)


def base_state(**kw):
    st = dict(v_arc=0.8, speed_max=0.8, avoiding=False, plan_cap=0.8,
              dyn_cap=None, dyn_action='none', dyn_min_clear=9.9,
              dyn_held_s=0.0, dyn_stop_hold_s=2.0, dyn_creep=0.15,
              tf_age=0.0, tf_slow=0.2, tf_slow_factor=0.4,
              plan_age=0.0, plan_stop_after=1.5, plan_slow_after=0.5,
              plan_slow_factor=0.4, rejoining=False, rejoin_speed=0.3,
              rejoin_reachable=True, v_min=0.1, v_gain=1.0, estop=False,
              tf_stop=0.5, scan_age=0.0, scan_stop_after=0.5, halted=False)
    st.update(kw)
    return st


def t_1_the_decision_actually_stops_the_car():
    v, r = rn.decide_speed(base_state(plan_age=3.0))
    check('a 3.0 s old plan commands zero', v, 0.0)
    check('a stale plan is reported as a stop reason', 'plan_stale' in r, True)

    v, r = rn.decide_speed(base_state(dyn_action='stop', dyn_held_s=0.1))
    check('a dynamic stop commands zero', v, 0.0)
    check('a dynamic stop is reported', 'dynamic_stop' in r, True)

    v, r = rn.decide_speed(base_state(dyn_action='stop', dyn_held_s=5.0,
                                      dyn_min_clear=0.0))
    check('contact while creeping commands zero', v, 0.0)

    v, r = rn.decide_speed(base_state(estop=True))
    check('estop commands zero', v, 0.0)
    check('estop is reported as a stop reason', 'estop' in r, True)

    v, r = rn.decide_speed(base_state(plan_cap=0.0, avoiding=False))
    check('an impassable plan commands zero even when not avoiding', v, 0.0)
    check('an impassable plan is reported', 'blocked' in r, True)

    v, r = rn.decide_speed(base_state(plan_age=None))
    check('no plan yet commands zero', v, 0.0)
    check('no plan yet is reported', 'no_plan' in r, True)

    v, r = rn.decide_speed(base_state(scan_age=3.0))
    check('a stale scan commands zero', v, 0.0)

    v, r = rn.decide_speed(base_state(tf_age=2.0))
    check('a stale transform commands zero', v, 0.0)

    v, r = rn.decide_speed(base_state(halted=True))
    check('a halt request commands zero', v, 0.0)

    v, r = rn.decide_speed(base_state(v_arc=0.05))
    check('a healthy slow plan still gets the v_min floor', v, 0.1)
    check('a healthy plan reports no stop reason', len(r), 0)


def t_9_nonfinite_commands_are_blocked():
    for bad in (float('nan'), float('inf'), -float('inf')):
        v, w, ok = rn.finite_cmd(bad, 0.0)
        check('v=%s is rejected' % bad, ok, False)
        check('v=%s publishes zero speed' % bad, v, 0.0)
        v, w, ok = rn.finite_cmd(0.3, bad)
        check('omega=%s is rejected' % bad, ok, False)
        check('omega=%s publishes zero speed' % bad, v, 0.0)
    v, w, ok = rn.finite_cmd(0.3, 0.2)
    check('finite command passes', ok, True)
    check('finite command keeps its speed', v, 0.3)


class FakePub(object):
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append((msg.linear.x, msg.angular.z))


class FakeNode(object):
    publish_cmd = rn.RaceNodeReal.publish_cmd
    request_stop = rn.RaceNodeReal.request_stop
    halt = rn.RaceNodeReal.halt

    def __init__(self):
        import threading
        self.out_lock = threading.Lock()
        self.halted = False
        self.finished = False
        self.estop = False
        self.started = True
        self.state = 'run'
        self.last_cmd = None
        self.nonfinite_blocked = 0
        self.cmd_pub = FakePub()
        self.logged = []

    def log(self, m):
        self.logged.append(m)


def t_2_the_last_command_after_a_stop_request_is_zero():
    n = FakeNode()
    n.publish_cmd(0.5, 0.3)
    check('a healthy command is published', n.last_cmd[0], 0.5)
    n.request_stop('ctrl+c')
    check('a stop request publishes zero', n.last_cmd[0], 0.0)
    n.publish_cmd(0.5, 0.3)
    check('a later control callback cannot resume driving', n.last_cmd[0], 0.0)
    check('nothing positive follows the stop',
          max(v for v, w in n.cmd_pub.sent[1:]), 0.0)


def t_3_estop_blocks_output_and_needs_a_restart():
    n = FakeNode()
    n.estop = True
    n.publish_cmd(0.6, 0.1)
    check('estop forces zero at the publisher', n.last_cmd[0], 0.0)
    n.estop = False
    n.started = False
    n.publish_cmd(0.6, 0.1)
    check('after release, output stays zero until go', n.last_cmd[0], 0.0)
    n.started = True
    n.publish_cmd(0.6, 0.1)
    check('after go, output resumes', n.last_cmd[0], 0.6)


def t_9_the_publisher_blocks_nonfinite_output():
    n = FakeNode()
    n.publish_cmd(float('nan'), 0.2)
    check('a NaN speed publishes zero', n.last_cmd[0], 0.0)
    check('the NaN was counted', n.nonfinite_blocked, 1)
    n.publish_cmd(0.4, float('inf'))
    check('a non-finite curvature publishes zero', n.last_cmd[0], 0.0)


def main():
    for fn in (t_1_stop_reason_beats_the_speed_floor,
               t_1_the_decision_actually_stops_the_car,
               t_9_nonfinite_commands_are_blocked,
               t_2_the_last_command_after_a_stop_request_is_zero,
               t_3_estop_blocks_output_and_needs_a_restart,
               t_9_the_publisher_blocks_nonfinite_output):
        print('')
        print('== %s ==' % fn.__name__)
        fn()
    print('')
    if FAILS:
        print('%d FAILURES: %s' % (len(FAILS), ', '.join(FAILS)))
        return 1
    print('all checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
