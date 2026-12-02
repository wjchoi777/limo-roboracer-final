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

    v, r = rn.decide_speed(base_state(plan_cap=0.0, rejoining=True,
                                      rejoin_reachable=True))
    check('a validated rejoin may still move through a blocked segment',
          v > 0.0, True)
    check('the blocked segment is not a stop reason during a validated rejoin',
          'blocked' in r, False)

    v, r = rn.decide_speed(base_state(plan_cap=0.0, rejoining=True,
                                      rejoin_reachable=False))
    check('a rejoin with no reachable target still stops', v, 0.0)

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


def t_6_rejoin_rejects_a_target_whose_approach_is_blocked():
    path = circle_path()
    ch = make_checker(path)
    cur = 400
    px, py = path['path_xy'][cur]
    yaw = float(path['path_heading'][cur])
    pose = (px - 0.6, py, yaw)
    tgt = (cur + 24) % len(path['path_xy'])
    tx, ty = path['path_xy'][tgt]
    mid = 0.5 * np.array([pose[0] + tx, pose[1] + ty])
    blocker = ob.box_outline(mid[0], mid[1], 0.5, 0.5, n=7)
    tgt_xy = path['path_xy'][tgt]
    free_clear, free_wall = rn.rejoin_path_clear(ch, pose, tgt_xy,
                                                 np.empty((0, 2)))
    check('with nothing in the way the approach is clear', free_clear > 0.2, True)
    obs_clear, obs_wall = rn.rejoin_path_clear(ch, pose, tgt_xy, blocker)
    check('a box on the approach is detected', obs_clear < 0.05, True)
    check('the blocked approach is rejected at a 0.10 m margin',
          rn.rejoin_is_safe(obs_clear, obs_wall, 0.10, 0.03), False)
    check('the clear approach is accepted',
          rn.rejoin_is_safe(free_clear, free_wall, 0.10, 0.03), True)
    check('a car already close to an obstacle is not asked for more room',
          rn.rejoin_is_safe(0.05, 0.5, 0.10, 0.03, cur_obs_clear=0.05), True)
    check('but it may not steer closer still',
          rn.rejoin_is_safe(0.01, 0.5, 0.10, 0.03, cur_obs_clear=0.05), False)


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


def t_10_reverse_is_off_unless_asked_and_never_in_race():
    check('q1 without the flag refuses reverse',
          rn.reverse_allowed('q1', False), False)
    check('q2 without the flag refuses reverse',
          rn.reverse_allowed('q2', False), False)
    check('q1 with the flag allows reverse',
          rn.reverse_allowed('q1', True), True)
    check('q3 with the flag allows reverse',
          rn.reverse_allowed('q3', True), True)
    check('race refuses reverse even with the flag',
          rn.reverse_allowed('race', True), False)


def t_10_reverse_needs_every_condition():
    ok = dict(forward_exhausted=True, escape_impossible=True, standstill_s=3.0,
              threshold_s=2.5, used_m=0.0, budget_m=0.6)
    check('all conditions met fires reverse', rn.reverse_gate(**ok)[0], True)
    for key, bad in (('forward_exhausted', False), ('escape_impossible', False),
                     ('standstill_s', 1.0)):
        st = dict(ok)
        st[key] = bad
        fire, why = rn.reverse_gate(**st)
        check('reverse blocked when %s is %s' % (key, bad), fire, False)
        check('the block is explained for %s' % key, len(why) > 0, True)
    st = dict(ok)
    st['used_m'] = 0.6
    check('a spent budget blocks reverse', rn.reverse_gate(**st)[0], False)


def t_10_reverse_distance_is_bounded_by_the_real_gap():
    d = rn.reverse_distance(rear_clear=1.00, stop_dist=0.10, step_cap=0.3,
                            used_m=0.0, budget_m=0.6)
    check('a wide gap is capped at the step limit', d, 0.3)
    d = rn.reverse_distance(rear_clear=0.32, stop_dist=0.10, step_cap=0.3,
                            used_m=0.0, budget_m=0.6)
    check('a tight gap uses clearance minus stopping distance', d, 0.22)
    d = rn.reverse_distance(rear_clear=0.12, stop_dist=0.10, step_cap=0.3,
                            used_m=0.0, budget_m=0.6)
    check('a gap at the stopping distance yields nothing', d, 0.02)
    d = rn.reverse_distance(rear_clear=0.05, stop_dist=0.10, step_cap=0.3,
                            used_m=0.0, budget_m=0.6)
    check('a gap under the stopping distance refuses to move', d, 0.0)
    d = rn.reverse_distance(rear_clear=1.00, stop_dist=0.10, step_cap=0.3,
                            used_m=0.45, budget_m=0.6)
    check('the remaining budget limits the step', d, 0.15, 1e-9)


def t_8_the_lidar_mounting_rotation_is_applied():
    yaw = rn.yaw_from_quat(0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
    check('a 90 degree quaternion reads back as 90 degrees', yaw, math.pi / 2.0, 1e-9)

    xs, ys = rn.scan_to_map(0.12, 0.0, math.pi / 2.0,
                            np.array([0.0]), np.array([1.0]))
    check('a forward beam from a 90 degree mount points left, x', float(xs[0]), 0.12, 1e-9)
    check('a forward beam from a 90 degree mount points left, y', float(ys[0]), 1.0, 1e-9)

    xs, ys = rn.scan_to_map(0.12, 0.0, 0.0, np.array([0.0]), np.array([1.0]))
    check('with no mount rotation the beam points forward, x', float(xs[0]), 1.12, 1e-9)
    check('with no mount rotation the beam points forward, y', float(ys[0]), 0.0, 1e-9)


def t_11_map_cell_centres_and_thresholds():
    res, origin = 0.05, (1.0, 2.0)
    wx, wy = rl.pixel_to_world(0, 0, 10, res, origin)
    check('pixel 0 maps to the centre of the first cell, x', wx, 1.025, 1e-9)
    px, py = rl.world_to_pixel(wx, wy, 10, res, origin)
    check('world_to_pixel inverts pixel_to_world, x', px, 0.0, 1e-9)
    check('world_to_pixel inverts pixel_to_world, y', py, 0.0, 1e-9)

    import tempfile
    import yaml as _y
    d = tempfile.mkdtemp()
    img = os.path.join(d, 'm.pgm')
    with open(img, 'wb') as fh:
        fh.write(b'P5\n2 1\n255\n' + bytes([255, 0]))
    ym = os.path.join(d, 'm.yaml')
    _y.safe_dump({'image': 'm.pgm', 'resolution': 0.05,
                  'origin': [0.0, 0.0, 0.0], 'negate': 0, 'mode': 'trinary',
                  'occupied_thresh': 0.65, 'free_thresh': 0.25}, open(ym, 'w'))
    free, occ, r, o, ip = rl.load_map(ym)
    check('a white cell is free', bool(free.ravel()[0]), True)
    check('a black cell is occupied', bool(occ.ravel()[1]), True)

    with open(img, 'wb') as fh:
        fh.write(b'P5\n3 1\n255\n' + bytes([254, 205, 0]))
    free, occ, r, o, ip = rl.load_map(ym)
    check('known free stays free', bool(free.ravel()[0]), True)
    check('unknown grey 205 is NOT free', bool(free.ravel()[1]), False)
    check('unknown grey 205 is not occupied either', bool(occ.ravel()[1]), False)
    check('occupied stays occupied', bool(occ.ravel()[2]), True)

    _y.safe_dump({'image': 'm.pgm', 'resolution': 0.05,
                  'origin': [0.0, 0.0, 0.3], 'negate': 0, 'mode': 'trinary'},
                 open(ym, 'w'))
    refused = False
    try:
        rl.load_map(ym)
    except ValueError:
        refused = True
    check('a rotated origin is refused rather than ignored', refused, True)


def t_16_reverse_steering_is_labelled_by_curvature():
    kl, curv_l, yaw_l = rn.reverse_steer(obstacle_side=+0.4, rev_kappa=1.2)
    check('an obstacle on the left keeps positive commanded curvature',
          kl, 1.2)
    check('positive curvature is labelled left by the curvature sign',
          curv_l, 'left')
    v = -0.15
    check('but reversing on positive curvature swings the nose right',
          (v * kl) < 0.0, True)
    check('and the yaw label says so', yaw_l, 'right')

    kr, curv_r, yaw_r = rn.reverse_steer(obstacle_side=-0.4, rev_kappa=1.2)
    check('an obstacle on the right keeps negative commanded curvature',
          kr, -1.2)
    check('negative curvature is labelled right by the curvature sign',
          curv_r, 'right')
    check('and the nose swings left away from it', yaw_r, 'left')

    check('the nose always swings away from the obstacle',
          yaw_l == 'right' and yaw_r == 'left', True)


def t_13_model_selection_order_and_unknown_refusal():
    sys.path.insert(0, os.path.join(os.path.dirname(RACE), 'diag'))
    import diaglib as dl
    m, src = dl.detect_model('PRO')
    check('the CLI override wins', m, 'PRO')
    check('and says so', src, 'override')

    os.environ['LIMO_MODEL'] = 'LIMO1'
    try:
        m, src = dl.detect_model(None)
        check('the environment is used when there is no override', m, 'LIMO1')
        check('and is named as the source', 'environment' in src, True)
        m, src = dl.detect_model('PRO')
        check('the override still beats the environment', m, 'PRO')
    finally:
        del os.environ['LIMO_MODEL']

    os.environ['LIMO_MODEL'] = 'NONSENSE'
    try:
        bad = False
        try:
            dl.detect_model(None)
        except ValueError:
            bad = True
        check('an unknown model name is refused', bad, True)
    finally:
        del os.environ['LIMO_MODEL']

    ok, problems = dl.validate_safety_keys(
        {'race': {'control': {'kappa_max': 2.0, 'rate_hz': 20.0},
                  'modes': {'q1': {'speed_max': 1.0}}},
         'vehicle': {'wheelbase_m': 0.2}})
    check('a sane config validates', ok, True)
    ok, problems = dl.validate_safety_keys(
        {'race': {'control': {'kappa_max': -1.0, 'rate_hz': 20.0},
                  'modes': {'q1': {'speed_max': 1.0}}},
         'vehicle': {'wheelbase_m': 0.2}})
    check('a negative kappa_max is rejected', ok, False)
    check('and the reason is named', len(problems) > 0, True)
    ok, problems = dl.validate_safety_keys(
        {'race': {'control': {'rate_hz': 20.0},
                  'modes': {'q1': {'speed_max': 1.0}}},
         'vehicle': {'wheelbase_m': 0.2}})
    check('a missing safety key is rejected', ok, False)


class FakePub(object):
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append((msg.linear.x, msg.angular.z))


class FakeNode(object):
    publish_cmd = rn.RaceNodeReal.publish_cmd
    _publish_twist = rn.RaceNodeReal._publish_twist
    request_stop = rn.RaceNodeReal.request_stop
    request_go = rn.RaceNodeReal.request_go
    halt = rn.RaceNodeReal.halt

    def __init__(self):
        import threading
        self.out_lock = threading.Lock()
        self.halted = False
        self.finished = False
        self.estop = False
        self.started = True
        self.initialized = True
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
    check('nothing that moves the car follows the stop',
          max(v for v, w in n.cmd_pub.sent[1:]) <= rn.diaglib.STOP_SPEED_MPS, True)
    check('and the stop on the wire never takes the driver through 0/0',
          sum(1 for v, w in n.cmd_pub.sent if v == 0.0 and w == 0.0), 0)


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
               t_4_5_the_plan_is_an_immutable_snapshot,
               t_6_rejoin_rejects_a_target_whose_approach_is_blocked,
               t_10_reverse_is_off_unless_asked_and_never_in_race,
               t_10_reverse_needs_every_condition,
               t_10_reverse_distance_is_bounded_by_the_real_gap,
               t_8_the_lidar_mounting_rotation_is_applied,
               t_11_map_cell_centres_and_thresholds,
               t_16_reverse_steering_is_labelled_by_curvature,
               t_13_model_selection_order_and_unknown_refusal):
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
