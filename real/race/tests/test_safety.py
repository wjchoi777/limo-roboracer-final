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
    if isinstance(want, (bool, str)) or isinstance(got, (bool, str)) \
            or want is None or got is None:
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


def circle_path(n=800, r=8.0):
    th = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    xy = np.stack([r * np.cos(th), r * np.sin(th)], axis=1)
    nrm = np.stack([np.cos(th), np.sin(th)], axis=1)
    hdg = th + 0.5 * math.pi
    ds = np.full(n, 2.0 * math.pi * r / n)
    return {'path_xy': xy, 'path_normals': nrm, 'path_heading': hdg,
            'path_ds': ds,
            'left_b': np.full(n, 1.0), 'right_b': np.full(n, 1.0),
            'path_kappa': np.full(n, 1.0 / r),
            'path_speed': np.full(n, 0.8)}


def make_checker(path):
    free = np.ones((400, 400), dtype=bool)
    field = rl.WallField(free, 0.05, (-10.0, -10.0), max_dist=2.0)
    ctl = {'lookahead_base': 0.2, 'lookahead_gain': 0.3, 'lookahead_min': 0.12,
           'kappa_max': 2.0, 'kappa_rate_limit': 5.0, 'lat_i_gain': 0.0,
           'lat_i_clamp': 0.0}
    return ob.TrajectoryChecker(path, field, ctl,
                                {'length': 0.19, 'width': 0.31},
                                {'step_s': 0.05, 'horizon_s': 1.0})


def t_7_rollout_starts_from_the_tracked_index():
    path = circle_path()
    ch = make_checker(path)
    true_idx = 400
    px, py = path['path_xy'][true_idx]
    yaw = float(path['path_heading'][true_idx])
    found = ch.nearest(px, py, true_idx)
    check('a hinted search finds the real index', found, true_idx)
    traj = ch.rollout((px, py, yaw), 0.8, 0.0,
                      np.zeros(len(path['path_xy'])), start_idx=true_idx)
    d0 = math.hypot(traj[0][1] - px, traj[0][2] - py)
    check('the rollout starts at the given pose', d0, 0.0, 1e-9)
    drift = max(abs(math.hypot(p[1], p[2]) - 8.0) for p in traj)
    check('the rollout stays on the circle it was seeded on', drift < 0.25, True)


def t_4_5_the_plan_is_an_immutable_snapshot():
    n = 20
    idxs = np.arange(5, 10)
    s1 = rn.build_snapshot(n, idxs, np.full(5, 0.3), np.full(5, 0.5), 0.8,
                           {'action': 'none'}, scan_t=100.0, pose_t=100.0,
                           done_t=100.1, info=[])
    check('the snapshot carries the offset', float(s1.offset[7]), 0.3)
    check('the snapshot carries the cap', float(s1.cap[7]), 0.5)
    check('outside the plan the offset is zero', float(s1.offset[0]), 0.0)
    check('outside the plan the cap is the maximum', float(s1.cap[0]), 0.8)
    check('the snapshot keeps the input scan time', s1.scan_t, 100.0)

    s2 = rn.build_snapshot(n, np.arange(12, 15), np.full(3, -0.2),
                           np.full(3, 0.2), 0.8, {'action': 'stop'},
                           scan_t=101.0, pose_t=101.0, done_t=101.2, info=[])
    check('building a new snapshot leaves the old offset alone',
          float(s1.offset[7]), 0.3)
    check('building a new snapshot leaves the old cap alone',
          float(s1.cap[7]), 0.5)
    check('the old snapshot keeps its own dynamic verdict',
          s1.dyn['action'], 'none')
    check('the new snapshot has the new verdict', s2.dyn['action'], 'stop')
    check('the arrays are not shared', s1.offset is s2.offset, False)

    check('plan age is measured from the input scan',
          rn.plan_age_of(s1, 100.6), 0.6, 1e-9)
    check('a missing snapshot has no age', rn.plan_age_of(None, 100.6), None)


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
               t_9_the_publisher_blocks_nonfinite_output,
               t_7_rollout_starts_from_the_tracked_index,
               t_4_5_the_plan_is_an_immutable_snapshot):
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
