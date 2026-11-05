#!/usr/bin/env python3
import argparse
import json
import math
import os
import random
import re
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(RACE))
sys.path.insert(0, RACE)
import racelib as rl

BASE_WORLD = os.path.join(REPO, 'src', 'limo_ros2', 'limo_car', 'worlds',
                          'roboracer', 'ifac_roboracer.world')

MODEL = """    <model name="gen_obstacle_%d">
      <static>true</static>
      <pose>%.6f %.6f 0.25 0 0 %.6f</pose>
      <link name="obstacle_link">
        <collision name="obstacle_collision">
          <geometry>
            <box>
              <size>%.3f %.3f 0.5</size>
            </box>
          </geometry>
        </collision>
        <visual name="obstacle_visual">
          <geometry>
            <box>
              <size>%.3f %.3f 0.5</size>
            </box>
          </geometry>
          <material>
            <ambient>0.85 0.25 0.1 1</ambient>
            <diffuse>0.85 0.25 0.1 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def load_path_and_transform(map_name):
    map_dir = os.path.join(RACE, 'maps', map_name)
    data, meta = rl.load_global_path(os.path.join(map_dir, 'global_path.npz'))
    with open(os.path.join(map_dir, 'start_pose.yaml')) as fh:
        sp = yaml.safe_load(fh) or {}
    st = sp.get('mapping_start') or {}
    mp, od = st.get('map'), st.get('odom')
    T_map_world = rl.se2_compose([float(mp[0]), float(mp[1]), float(mp[2])],
                                 rl.se2_inverse([float(od[0]), float(od[1]), float(od[2])]))
    T_world_map = rl.se2_inverse(T_map_world)
    free, occ, res, origin, img = rl.load_map(os.path.join(map_dir, 'map.yaml'))
    drivable = rl.drivable_mask(free, occ, res, origin, (data['path_xy'][0, 0],
                                                         data['path_xy'][0, 1]))
    field = rl.WallField(drivable, res, origin, max_dist=4.0)
    return data, field, T_map_world, T_world_map


def corridor_at(field, p, nrm, max_w=2.5):
    left = rl.ray_free_len(field, p[0], p[1], nrm[0], nrm[1], max_w)
    right = rl.ray_free_len(field, p[0], p[1], -nrm[0], -nrm[1], max_w)
    return left, right


def generate(seed, data, field, cfg):
    rng = random.Random(seed)
    P = data['path_xy']
    N = data['path_normals']
    n = len(P)
    want = rng.randint(cfg['min_count'], cfg['max_count'])
    start_guard = int(cfg['start_guard_m'] / cfg['mean_ds'])
    placed = []
    tries = 0
    while len(placed) < want and tries < 4000:
        tries += 1
        i = rng.randrange(start_guard, n - start_guard)
        size = round(rng.uniform(cfg['size_min'], cfg['size_max']), 3)
        left, right = corridor_at(field, P[i], N[i])
        width = left + right
        if width < size + cfg['pass_width'] + 2 * cfg['wall_keep']:
            continue
        room = width - size - cfg['pass_width'] - 2 * cfg['wall_keep']
        if room < 0:
            continue
        lat_lo = -right + cfg['wall_keep'] + 0.5 * size
        lat_hi = left - cfg['wall_keep'] - 0.5 * size
        if lat_hi <= lat_lo:
            continue
        for _ in range(30):
            lat = rng.uniform(lat_lo, lat_hi)
            gap_l = left - (lat + 0.5 * size)
            gap_r = right + (lat - 0.5 * size)
            if max(gap_l, gap_r) < cfg['pass_width']:
                continue
            x = P[i, 0] + N[i, 0] * lat
            y = P[i, 1] + N[i, 1] * lat
            if field.clearance_at(x, y) < 0.5 * size + cfg['wall_keep'] * 0.5:
                continue
            too_close = False
            for q in placed:
                if math.hypot(q['x'] - x, q['y'] - y) < cfg['min_sep'] + 0.5 * (size + q['size']):
                    too_close = True
                    break
            if too_close:
                continue
            placed.append({'idx': i, 'x': float(x), 'y': float(y), 'size': size,
                           'lat': float(lat), 'gap_left': float(gap_l),
                           'gap_right': float(gap_r),
                           'pass_width': float(max(gap_l, gap_r)),
                           'corridor_w': float(width)})
            break
    return placed


def write_world(path, obstacles, T_world_map, base_text):
    blocks = []
    for k, o in enumerate(obstacles, start=1):
        w = rl.se2_compose(T_world_map, [o['x'], o['y'], 0.0])
        blocks.append(MODEL % (k, w[0], w[1], 0.0, o['size'], o['size'],
                               o['size'], o['size']))
    idx = base_text.rindex('</world>')
    out = base_text[:idx] + ''.join(blocks) + base_text[idx:]
    with open(path, 'w') as fh:
        fh.write(out)


def main():
    ap = argparse.ArgumentParser(
        description='generate rule-compliant random static obstacle worlds')
    ap.add_argument('--map-name', default='sim_track')
    ap.add_argument('--seeds', type=int, default=20)
    ap.add_argument('--seed0', type=int, default=1)
    ap.add_argument('--outdir', default=os.path.join(HERE, 'generated'))
    ap.add_argument('--base-world', default=BASE_WORLD)
    ap.add_argument('--size-min', type=float, default=0.20)
    ap.add_argument('--size-max', type=float, default=0.45)
    ap.add_argument('--min-sep', type=float, default=1.0)
    ap.add_argument('--pass-width', type=float, default=0.50)
    ap.add_argument('--wall-keep', type=float, default=0.03)
    ap.add_argument('--min-count', type=int, default=2)
    ap.add_argument('--max-count', type=int, default=4)
    ap.add_argument('--start-guard-m', type=float, default=3.0)
    args = ap.parse_args()

    if not os.path.isfile(args.base_world):
        print('base world not found: %s' % args.base_world)
        return 2
    data, field, T_map_world, T_world_map = load_path_and_transform(args.map_name)
    mean_ds = float(data['path_ds'].sum()) / len(data['path_xy'])
    cfg = {'size_min': args.size_min, 'size_max': args.size_max,
           'min_sep': args.min_sep, 'pass_width': args.pass_width,
           'wall_keep': args.wall_keep, 'min_count': args.min_count,
           'max_count': args.max_count, 'start_guard_m': args.start_guard_m,
           'mean_ds': mean_ds}
    base_text = open(args.base_world).read()
    os.makedirs(args.outdir, exist_ok=True)
    index = []
    print('map %s, path %d points, mean spacing %.4f m'
          % (args.map_name, len(data['path_xy']), mean_ds))
    print('rules: square 0.20-0.45 m, centres at least %.2f m apart, a passable gap of '
          'at least %.2f m' % (args.min_sep, args.pass_width))
    print('')
    for k in range(args.seeds):
        seed = args.seed0 + k
        obs = generate(seed, data, field, cfg)
        name = 'rand_seed%03d' % seed
        wpath = os.path.join(args.outdir, name + '.world')
        write_world(wpath, obs, T_world_map, base_text)
        sep = min([math.hypot(a['x'] - b['x'], a['y'] - b['y'])
                   for i, a in enumerate(obs) for b in obs[i + 1:]], default=float('inf'))
        entry = {'seed': seed, 'name': name, 'world': wpath, 'count': len(obs),
                 'min_pass_width_m': min([o['pass_width'] for o in obs], default=None),
                 'min_separation_m': None if math.isinf(sep) else sep,
                 'max_size_m': max([o['size'] for o in obs], default=None),
                 'obstacles': obs}
        index.append(entry)
        print('%s  %d obstacles, sizes %.2f-%.2f m, min pass width %.2f m, min separation %s'
              % (name, len(obs),
                 min([o['size'] for o in obs], default=0),
                 max([o['size'] for o in obs], default=0),
                 entry['min_pass_width_m'] or 0.0,
                 'n/a' if entry['min_separation_m'] is None
                 else '%.2f m' % entry['min_separation_m']))
    ipath = os.path.join(args.outdir, 'index.json')
    with open(ipath, 'w') as fh:
        json.dump({'map_name': args.map_name, 'rules': cfg, 'worlds': index}, fh, indent=2)
    bad = [e for e in index
           if (e['min_pass_width_m'] or 0) < args.pass_width - 1e-6
           or (e['min_separation_m'] is not None and e['min_separation_m'] < args.min_sep - 1e-6)
           or (e['max_size_m'] or 0) > args.size_max + 1e-6]
    print('')
    print('wrote %d worlds and %s' % (len(index), ipath))
    if bad:
        print('WARNING: %d worlds violate a rule: %s' % (len(bad), [e['name'] for e in bad]))
        return 1
    print('every world satisfies the size, separation and pass-width rules')
    return 0


if __name__ == '__main__':
    sys.exit(main())
