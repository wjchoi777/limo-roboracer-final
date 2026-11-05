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

FAILS = []


def check(name, got, want, tol=1e-6):
    if math.isinf(want) or math.isinf(got):
        ok = got == want
    else:
        ok = abs(got - want) <= tol
    print('%-58s got %10.5f  want %10.5f  %s' % (name, got, want, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def check_bool(name, got, want):
    ok = bool(got) == bool(want)
    print('%-58s got %10s  want %10s  %s' % (name, got, want, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def t_footprint_geometry():
    fp = ob.footprint(0.0, 0.0, 0.0, 0.4, 0.2)
    check('footprint max |x| = half length', float(np.abs(fp[:, 0]).max()), 0.2)
    check('footprint max |y| = half width', float(np.abs(fp[:, 1]).max()), 0.1)
    fp90 = ob.footprint(0.0, 0.0, math.pi / 2, 0.4, 0.2)
    check('footprint rotated 90deg: max |x| = half width',
          float(np.abs(fp90[:, 0]).max()), 0.1, 1e-9)
    check('footprint rotated 90deg: max |y| = half length',
          float(np.abs(fp90[:, 1]).max()), 0.2, 1e-9)
    fp_off = ob.footprint(3.0, -2.0, 0.0, 0.4, 0.2)
    check('footprint translates', float(fp_off[:, 0].mean()), 3.0, 1e-9)


def t_box_distance_axis_aligned():
    fp = ob.footprint(0.0, 0.0, 0.0, 0.4, 0.2)
    check('box 1.0 m ahead, gap = 1.0 - 0.2 - 0.25',
          ob.footprint_box_distance(fp, 1.0, 0.0, 0.5, 0.5), 0.55)
    check('box 1.0 m to the left, gap = 1.0 - 0.1 - 0.25',
          ob.footprint_box_distance(fp, 0.0, 1.0, 0.5, 0.5), 0.65)
    check('touching box gives 0', ob.footprint_box_distance(fp, 0.45, 0.0, 0.5, 0.5), 0.0)
    check('overlapping box gives 0', ob.footprint_box_distance(fp, 0.1, 0.0, 0.5, 0.5), 0.0)
    check('box exactly at the corner distance',
          ob.footprint_box_distance(fp, 0.2 + 0.25 + 0.3, 0.0, 0.5, 0.5), 0.3)


def t_box_distance_diagonal():
    fp = ob.footprint(0.0, 0.0, 0.0, 0.4, 0.2)
    d = ob.footprint_box_distance(fp, 1.0, 1.0, 0.5, 0.5)
    want = math.hypot(1.0 - 0.25 - 0.2, 1.0 - 0.25 - 0.1)
    check('box on the diagonal matches the corner-to-corner distance', d, want, 2e-3)


def t_box_distance_rotated():
    fp = ob.footprint(0.0, 0.0, math.pi / 4, 0.4, 0.2)
    d0 = ob.footprint_box_distance(fp, 2.0, 0.0, 0.5, 0.5)
    corner = max(float(fp[:, 0].max()), 0.0)
    check('rotated footprint vs box ahead uses the rotated extent',
          d0, 2.0 - 0.25 - corner, 3e-3)
    fp2 = ob.footprint(0.0, 0.0, 0.0, 0.4, 0.2)
    d_rot_box = ob.footprint_box_distance(fp2, 1.0, 0.0, 0.5, 0.5, yaw=math.pi / 4)
    check_bool('box rotated 45deg is nearer than axis aligned', d_rot_box < 0.55, True)


def t_point_distance():
    fp = ob.footprint(0.0, 0.0, 0.0, 0.4, 0.2)
    pts = np.array([[1.0, 0.0], [0.5, 0.0]])
    check('nearest of two points', ob.footprint_obstacle_distance(fp, pts), 0.3)
    check('no points gives inf', ob.footprint_obstacle_distance(fp, np.zeros((0, 2))),
          float('inf'))


def t_wall_threshold():
    check('wall threshold at 0 m is the base', float(ob.wall_threshold(0.0, 0.15, 0.05)), 0.15)
    d = 4.0
    want = 0.15 + 4.0 * math.tan(math.radians(3.0))
    check('wall threshold at 4 m with 3 deg of yaw uncertainty',
          float(ob.wall_threshold(d, 0.15, math.radians(3.0))), want)
    check('wall threshold is capped', float(ob.wall_threshold(50.0, 0.15, 0.1, cap_m=0.8)), 0.8)


def t_detect_range():
    cfg = {'decel_mps2': 1.2, 'entry_m': 2.0, 'pad_m': 0.6, 'min_m': 1.5, 'max_m': 4.0}
    check('detect range at rest is the floor', ob.detect_range(0.0, cfg, 1.0), 2.6)
    v = 1.0
    want = min(v * v / 2.4 + 2.6, 4.0)
    check('detect range at 1 m/s', ob.detect_range(v, cfg, 1.0), want)
    check('detect range is capped', ob.detect_range(5.0, cfg, 1.0), 4.0)


def t_cluster():
    a = np.array([[0.0, 0.0], [0.05, 0.0], [0.0, 0.05]])
    b = np.array([[2.0, 2.0], [2.05, 2.0]])
    cs = ob.cluster_points(np.vstack([a, b]), 0.05, link_cells=1, min_points=2)
    check('two separated groups cluster into two', float(len(cs)), 2.0)
    sizes = sorted(c['n'] for c in cs)
    check('cluster sizes', float(sizes[0]), 2.0)
    check('cluster sizes', float(sizes[1]), 3.0)
    far = ob.cluster_points(np.array([[0.0, 0.0], [0.5, 0.0]]), 0.05, 1, 1)
    check('points 0.5 m apart do not link', float(len(far)), 2.0)


def t_tracker_constant_velocity():
    ob.Track._next_id = 1
    cfg = {'gate_m': 0.6, 'confirm_hits': 3, 'dynamic_speed': 0.1, 'dynamic_hits': 4,
           'static_hold_s': 0.6, 'meas_sigma': 0.03, 'accel_sigma': 0.8,
           'static_forget_s': 25.0, 'dynamic_forget_s': 0.8, 'tentative_forget_s': 0.5}
    trk = ob.Tracker(cfg)
    vx = 0.3
    t = 0.0
    for k in range(14):
        x = 1.0 + vx * t
        c = [{'points': np.array([[x, 0.0]]), 'centre': np.array([x, 0.0]),
              'lo': np.array([x - 0.1, -0.1]), 'hi': np.array([x + 0.1, 0.1]), 'n': 6}]
        trk.step(c, t)
        t += 0.13
    tr = trk.tracks[0]
    check('tracked vx converges to the true 0.3 m/s', tr.x[2], vx, 0.05)
    check_bool('moving target is classified dynamic', not tr.static, True)
    check_bool('track is confirmed', tr.confirmed, True)

    ob.Track._next_id = 1
    trk2 = ob.Tracker(cfg)
    t = 0.0
    for k in range(14):
        c = [{'points': np.array([[2.0, 1.0]]), 'centre': np.array([2.0, 1.0]),
              'lo': np.array([1.85, 0.85]), 'hi': np.array([2.15, 1.15]), 'n': 9}]
        trk2.step(c, t)
        t += 0.13
    tr2 = trk2.tracks[0]
    check('stationary target speed stays near zero', tr2.speed, 0.0, 0.05)
    check_bool('stationary target is classified static', tr2.static, True)
    check_bool('0.3 m box is obstacle-sized', tr2.kind == 'obstacle-sized', True)


def t_aligner_recovers_a_known_offset():
    free = np.zeros((120, 120), dtype=bool)
    free[20:100, 20:100] = True
    res, origin = 0.05, (0.0, 0.0)
    field = rl.WallField(free, res, origin, max_dist=2.0)
    h = free.shape[0]
    wall_pts = []
    for py in range(20, 100, 2):
        for px in (20, 99):
            wall_pts.append(rl.pixel_to_world(px, py, h, res, origin))
    for px in range(20, 100, 2):
        for py in (20, 99):
            wall_pts.append(rl.pixel_to_world(px, py, h, res, origin))
    wall_pts = np.array(wall_pts)
    cfg = {'enable': True, 'trans_range_m': 0.15, 'rot_range_rad': 0.0,
           'coarse_trans_m': 0.05, 'fine_steps': 3, 'wall_band_m': 0.30,
           'min_points': 20, 'max_points': 400, 'quality_floor': 0.05}
    al = ob.ScanAligner(field, cfg)
    shifted = wall_pts + np.array([0.10, -0.05])
    dx, dy, dyaw, q = al.align(shifted, (2.5, 2.5))
    check('aligner recovers the x shift', dx, -0.10, 0.03)
    check('aligner recovers the y shift', dy, 0.05, 0.03)
    check_bool('aligner reports usable quality', q > 0.05, True)


def _straight_path(n=400, length=20.0):
    xs = np.linspace(0.0, length, n, endpoint=False)
    pts = np.stack([xs, np.zeros(n)], axis=1)
    tangent, normals = rl.compute_normals(pts)
    kappa, ds, heading = rl.path_curvature(pts)
    ds = np.full(n, length / n)
    heading = np.zeros(n)
    normals = np.stack([np.zeros(n), np.ones(n)], axis=1)
    return {'path_xy': pts, 'path_normals': normals, 'path_heading': heading,
            'path_ds': ds, 'path_kappa': np.zeros(n),
            'left_b': np.full(n, 1.0), 'right_b': np.full(n, 1.0),
            'path_speed': np.full(n, 0.8)}


def t_rollout_tracks_a_straight_line():
    free = np.ones((200, 600), dtype=bool)
    field = rl.WallField(free, 0.05, (0.0, -5.0), max_dist=2.0)
    path = _straight_path()
    ctl = {'lookahead_base': 0.2, 'lookahead_gain': 0.3, 'lookahead_min': 0.12,
           'kappa_max': 2.0, 'kappa_rate_limit': 5.0, 'lat_i_gain': 0.0,
           'lat_i_clamp': 0.0}
    ch = ob.TrajectoryChecker(path, field, ctl, {'length': 0.19, 'width': 0.31},
                              {'step_s': 0.05, 'horizon_s': 2.0})
    traj = ch.rollout((0.0, 0.0, 0.0), 0.8, 0.0, np.zeros(len(path['path_xy'])))
    ys = [abs(p[2]) for p in traj]
    check('rollout on a straight path stays on it', max(ys), 0.0, 1e-6)
    check('rollout advances v*t', traj[-1][1], 0.8 * 2.0, 0.05)


def t_rollout_falls_short_of_a_step_offset():
    free = np.ones((200, 600), dtype=bool)
    field = rl.WallField(free, 0.05, (0.0, -5.0), max_dist=2.0)
    path = _straight_path()
    n = len(path['path_xy'])
    ctl = {'lookahead_base': 0.2, 'lookahead_gain': 0.3, 'lookahead_min': 0.12,
           'kappa_max': 2.0, 'kappa_rate_limit': 5.0, 'lat_i_gain': 0.0,
           'lat_i_clamp': 0.0}
    ch = ob.TrajectoryChecker(path, field, ctl, {'length': 0.19, 'width': 0.31},
                              {'step_s': 0.05, 'horizon_s': 2.0})
    off = np.zeros(n)
    k0 = int(0.01 * n)
    off[k0:] = 0.5
    traj = ch.rollout((0.0, 0.0, 0.0), 0.8, 0.0, off)
    at_half = [p for p in traj if p[0] >= 0.5][0][2]
    reached = max(p[2] for p in traj)
    check_bool('rollout lags a 0.5 m step at t=0.5 s', at_half < 0.35, True)
    check_bool('rollout converges to the step by the horizon', reached > 0.45, True)
    print('   rollout: %.3f m at t=0.5 s, %.3f m peak, against a 0.500 m step'
          % (at_half, reached))


def t_rollout_detects_a_box_the_plan_misses():
    free = np.ones((200, 600), dtype=bool)
    field = rl.WallField(free, 0.05, (0.0, -5.0), max_dist=2.0)
    path = _straight_path()
    n = len(path['path_xy'])
    ctl = {'lookahead_base': 0.2, 'lookahead_gain': 0.3, 'lookahead_min': 0.12,
           'kappa_max': 2.0, 'kappa_rate_limit': 5.0, 'lat_i_gain': 0.0,
           'lat_i_clamp': 0.0}
    ch = ob.TrajectoryChecker(path, field, ctl, {'length': 0.19, 'width': 0.31},
                              {'step_s': 0.05, 'horizon_s': 2.0})
    off = np.zeros(n)
    k0 = int(0.02 * n)
    off[k0:] = 0.45
    box = ob.box_outline(1.0, 0.0, 0.3, 0.3, n=8)
    ideal_fp = ob.footprint(1.0 - 0.0, 0.45, 0.0, 0.19, 0.31)
    ideal_clear = ob.footprint_obstacle_distance(ideal_fp, box)
    traj = ch.rollout((0.0, 0.0, 0.0), 0.8, 0.0, off)
    roll_clear, _ = ch.clearances(traj, box)
    print('   ideal-profile clearance %.3f m, executed-trajectory clearance %.3f m'
          % (ideal_clear, roll_clear))
    check_bool('the executed trajectory is tighter than the ideal profile',
               roll_clear < ideal_clear, True)


def main():
    for fn in (t_footprint_geometry, t_box_distance_axis_aligned, t_box_distance_diagonal,
               t_box_distance_rotated, t_point_distance, t_wall_threshold, t_detect_range,
               t_cluster, t_tracker_constant_velocity, t_aligner_recovers_a_known_offset,
               t_rollout_tracks_a_straight_line, t_rollout_falls_short_of_a_step_offset,
               t_rollout_detects_a_box_the_plan_misses):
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
