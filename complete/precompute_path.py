#!/usr/bin/env python3
import argparse
import os
import sys
import time

import math

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import race_node as rn

WS = '/home/wj/LIMO_GAZEBO/ws_limo_humble'

DEFAULTS = {
    'map_yaml': os.path.join(WS, 'maps/track_newmap.yaml'),
    'world_file': os.path.join(WS, 'src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world'),
    'vehicle_half_width': 0.155,
    'safety_margin': 0.05,
    'max_speed': 1.0,
    'a_lat_max': 1.4,
    'a_long_max': 0.6,
    'v_floor': 0.2,
    'yaw_rate_max': 1.6,
    'path_points': 800,
    'smoothing_iterations': 0,
    'smoothing_step': 0.3,
    'recenter_rounds': 2,
    'recenter_smooth': 0.03,
    'race_margin': 0.36,
    'race_iters': 3000,
    'seed_mode': 'odom',
    'lap_odom': os.path.join(WS, 'complete/lap_odom.npy'),
    'kappa_cap': 0.0,
    'kappa_rounds': 300,
    'seed_smooth': 15,
    'candidates': '15:2,0:2,25:3',
    'kappa_floor': 0.24,
    'kappa_allow': 0.12,
    'clear_floor': 0.0,
    'parallel': 1,
    'center_weight': 0.0,
    'map_align': 1,
    'start_x': 0.0,
    'start_y': 1.0,
}

EXTRA = {
    'raceline_mode': 'curvature',
    'length_rounds': 400,
}


def build_length_path(cfg, kappa_cap, rounds):
    free_mask, occ_mask, res, origin = rn.load_occupancy(cfg['map_yaml'])
    walls = rn.load_world_walls(cfg['world_file'])
    comb = rn.rasterize_walls(free_mask, res, origin, walls)
    n_out = int(cfg['path_points'])
    raw = rn.extract_centerline(comb, res, origin)
    raw = rn.project_clear(raw, comb, res, origin)
    gaps = np.linalg.norm(np.diff(raw, axis=0, append=raw[0:1]), axis=1)
    raw = raw[gaps > 1e-4]
    center = rn.resample_closed_curve(raw, n_out, smooth_factor=0.02 * len(raw))
    for _ in range(int(cfg['recenter_rounds'])):
        _, nrm = rn.compute_normals(center)
        cl, cr = rn.compute_track_bounds(center, nrm, comb, res, origin)
        center = center + nrm * (0.5 * (np.asarray(cl) - np.asarray(cr)))[:, None]
        center = rn.resample_closed_curve(center, n_out, smooth_factor=float(cfg['recenter_smooth']) * n_out)
    _, nrm = rn.compute_normals(center)
    nidx = rn.near_walls(walls, center, 60)
    base = rn.local_clear(walls, nidx, center)
    need = np.minimum(float(cfg['race_margin']), base)
    off = np.zeros(len(center))
    step = 0.3
    for _ in range(int(cfg['race_iters'])):
        cur = center + nrm * off[:, None]
        lap = 0.5 * (np.roll(cur, 1, axis=0) + np.roll(cur, -1, axis=0)) - cur
        off = rn.project_offsets(center, nrm, walls, nidx, off + step * np.einsum('ij,ij->i', lap, nrm), need)
    pts = center + nrm * off[:, None]
    for _ in range(int(rounds)):
        k, ds, _ = rn.path_curvature(pts)
        bad = np.abs(k) > kappa_cap
        if not bad.any():
            break
        wgt = np.zeros(len(off))
        idx = np.where(bad)[0]
        for d in range(-3, 4):
            wgt[(idx + d) % len(off)] = 1.0
        sm = rn.smooth_circ(off, 7)
        off = np.where(wgt > 0, 0.6 * off + 0.4 * sm, off)
        off = rn.project_offsets(center, nrm, walls, nidx, off, need)
        pts = center + nrm * off[:, None]
    pts = rn.resample_closed_curve(pts, n_out, smooth_factor=0.0)
    kappa, ds, heading = rn.path_curvature(pts)
    speed = rn.velocity_profile(kappa, ds, float(cfg['max_speed']), float(cfg['a_lat_max']),
                                float(cfg['a_long_max']), float(cfg['v_floor']), float(cfg['yaw_rate_max']))
    _, pn = rn.compute_normals(pts)
    lb, rb = rn.exact_bounds(pts, pn, walls)
    return {'path_xy': pts, 'path_heading': heading, 'path_speed': speed, 'path_kappa': kappa,
            'path_ds': ds, 'path_normals': pn, 'left_b': np.asarray(lb), 'right_b': np.asarray(rb),
            'walls': walls}


def main():
    ap = argparse.ArgumentParser()
    for k, v in DEFAULTS.items():
        ap.add_argument('--' + k, type=type(v), default=v)
    for k, v in EXTRA.items():
        ap.add_argument('--' + k, type=type(v), default=v)
    ap.add_argument('--out', default=os.path.join(WS, 'complete/global_path.npz'))
    args = ap.parse_args()
    cfg = {k: getattr(args, k) for k in DEFAULTS}
    mode = args.raceline_mode
    cap = cfg['kappa_cap']
    if cap <= 0.0:
        cap = min(math.tan(0.42) / 0.24, cfg['a_lat_max'] / max(cfg['max_speed'] ** 2, 1e-6))

    t0 = time.time()
    if mode == 'length':
        data = build_length_path(cfg, cap, args.length_rounds)
    else:
        data = rn.build_global_path(cfg)
    t_build = time.time() - t0
    rn.save_global_path(data, cfg, args.out)
    t_total = time.time() - t0

    pts = data['path_xy']
    speed = data['path_speed']
    kappa = data['path_kappa']
    ds = data['path_ds']
    walls = data['walls']
    min_clear = min(rn.wall_clearance(walls, x, y) for x, y in pts)
    print(f'points={len(pts)} length={ds.sum():.2f} m')
    print(f'speed min={speed.min():.3f} max={speed.max():.3f} mean={speed.mean():.3f} m/s')
    print(f'max |kappa|={np.abs(kappa).max():.3f} min wall clearance on path={min_clear:.3f} m')
    est = float((ds / np.maximum(speed, 1e-3)).sum())
    print(f'ideal lap estimate={est:.2f} s')
    print(f'mode={mode} kappa_cap={cap:.3f} n_over_cap={int((np.abs(kappa) > cap).sum())}')
    print(f'build time={t_build:.2f} s  total(with save)={t_total:.2f} s')
    print(f'saved {args.out} ({os.path.getsize(args.out)} bytes)')

    bc = data.get('score_minclr')
    body = float(bc) if bc is not None else float('nan')
    n8 = int(data.get('score_n_lt08', 0))
    length = float(ds.sum())
    maxk = float(np.abs(kappa).max())
    fails = []
    if not (41.0 <= length <= 46.0):
        fails.append(f'length {length:.2f} m outside 41-46 m')
    steer_cap = math.tan(0.42) / 0.24
    if maxk > steer_cap:
        fails.append(f'max |kappa| {maxk:.2f} over the steering limit {steer_cap:.2f}')
    if body == body and body < 0.07:
        fails.append(f'body clearance {body:.4f} m under 0.07 m')
    if min_clear < 0.15:
        fails.append(f'path wall clearance {min_clear:.3f} m under 0.15 m')
    bar = '=' * 70
    print('')
    print(bar)
    if fails:
        print('  RETRY  -  this path is not safe to drive')
        for f in fails:
            print('           ' + f)
        print('')
        print('           retry with a different candidate set (about 70 s):')
        print('             python3 complete/precompute_path.py --candidates 10:2,20:2,30:3,5:1')
        print('           if that still fails, remap from the default spawn')
    else:
        print(f'  PASS  -  length {length:.2f} m, max |kappa| {maxk:.2f}, '
              f'body clearance {body:.3f} m, est lap {est:.1f} s')
    print(bar)
    print('')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
