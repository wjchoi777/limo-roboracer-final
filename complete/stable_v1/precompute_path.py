#!/usr/bin/env python3
import argparse
import os
import sys
import time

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
    'race_margin': 0.26,
    'race_iters': 3000,
}


def main():
    ap = argparse.ArgumentParser()
    for k, v in DEFAULTS.items():
        ap.add_argument('--' + k, type=type(v), default=v)
    ap.add_argument('--out', default=os.path.join(WS, 'complete/global_path.npz'))
    args = ap.parse_args()
    cfg = {k: getattr(args, k) for k in DEFAULTS}

    t0 = time.time()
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
    print(f'build time={t_build:.2f} s  total(with save)={t_total:.2f} s')
    print(f'saved {args.out} ({os.path.getsize(args.out)} bytes)')


if __name__ == '__main__':
    main()
