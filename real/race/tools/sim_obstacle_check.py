#!/usr/bin/env python3
import argparse
import csv
import json
import math
import os
import re
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
sys.path.insert(0, RACE)
import racelib as rl

MODEL_RE = re.compile(
    r'<model name="([^"]*obstacle[^"]*)">(.*?)</model>', re.S | re.I)
POSE_RE = re.compile(r'<pose>([^<]+)</pose>')
SIZE_RE = re.compile(r'<collision[^>]*>.*?<box>\s*<size>([^<]+)</size>', re.S)


def parse_obstacles(world_path):
    text = open(world_path).read()
    out = []
    for name, body in MODEL_RE.findall(text):
        pm = POSE_RE.search(body)
        sm = SIZE_RE.search(body)
        if not pm or not sm:
            continue
        pv = [float(v) for v in pm.group(1).split()]
        sv = [float(v) for v in sm.group(1).split()]
        yaw = pv[5] if len(pv) >= 6 else 0.0
        out.append({'name': name, 'x': pv[0], 'y': pv[1], 'yaw': yaw,
                    'sx': sv[0], 'sy': sv[1]})
    return out


def box_corners(o):
    hx, hy = o['sx'] / 2.0, o['sy'] / 2.0
    c, s = math.cos(o['yaw']), math.sin(o['yaw'])
    pts = []
    for t in np.linspace(-hx, hx, 14):
        pts += [(t, -hy), (t, hy)]
    for t in np.linspace(-hy, hy, 14):
        pts += [(-hx, t), (hx, t)]
    p = np.array(pts)
    return np.stack([o['x'] + c * p[:, 0] - s * p[:, 1],
                     o['y'] + s * p[:, 0] + c * p[:, 1]], axis=1)


def main():
    ap = argparse.ArgumentParser(
        description='minimum distance between the car body and each static Gazebo obstacle')
    ap.add_argument('--csv', required=True, help='race_raw.csv from race_node_real --sim')
    ap.add_argument('--world', required=True, help='the Gazebo world that was running')
    ap.add_argument('--body-length', type=float, default=0.322)
    ap.add_argument('--body-width', type=float, default=0.220)
    ap.add_argument('--pose', choices=['gt', 'map'], default='gt',
                    help='which pose columns to use (gt = Gazebo ground truth)')
    ap.add_argument('--out', default=None, help='write a json summary here')
    ap.add_argument('--start-pose', default=None,
                    help='start_pose.yaml used to map Gazebo world coordinates into the map '
                         'frame; required when --pose gt, which logs map-frame poses')
    ap.add_argument('--map-name', default='track_real',
                    help='map directory under real/race/maps for the default start_pose.yaml')
    args = ap.parse_args()

    obs = parse_obstacles(args.world)
    if not obs:
        print('no obstacle model found in %s' % args.world)
        return 2
    print('world %s' % args.world)
    for o in obs:
        print('  %-24s world (%+.3f, %+.3f) yaw %+.3f rad, box %.3f x %.3f m'
              % (o['name'], o['x'], o['y'], o['yaw'], o['sx'], o['sy']))

    sp_path = args.start_pose or os.path.join(RACE, 'maps', args.map_name, 'start_pose.yaml')
    T = None
    if os.path.isfile(sp_path):
        with open(sp_path) as fh:
            d = yaml.safe_load(fh) or {}
        st = d.get('mapping_start') or {}
        mp, od = st.get('map'), st.get('odom')
        if mp and od:
            T = rl.se2_compose([float(mp[0]), float(mp[1]), float(mp[2])],
                               rl.se2_inverse([float(od[0]), float(od[1]), float(od[2])]))
    if T is None:
        print('')
        print('no world -> map transform available from %s' % sp_path)
        print('the car poses in the csv are in the map frame, the obstacles above are in the')
        print('Gazebo world frame, so the distances would be meaningless. Refusing to guess.')
        return 2
    print('')
    print('world -> map transform (%+.4f, %+.4f, %+.4f rad) from %s'
          % (T[0], T[1], T[2], sp_path))
    for o in obs:
        m = rl.se2_compose(T, [o['x'], o['y'], o['yaw']])
        o['x'], o['y'], o['yaw'] = m[0], m[1], m[2]
        print('  %-24s map   (%+.3f, %+.3f) yaw %+.3f rad'
              % (o['name'], o['x'], o['y'], o['yaw']))

    xk = 'gt_x' if args.pose == 'gt' else 'map_x'
    yk = 'gt_y' if args.pose == 'gt' else 'map_y'
    ak = 'gt_yaw' if args.pose == 'gt' else 'map_yaw'
    poses = []
    with open(args.csv) as fh:
        for row in csv.DictReader(fh):
            try:
                rep = None
                try:
                    rep = float(row.get('obs_clear'))
                except (TypeError, ValueError):
                    rep = None
                poses.append((float(row[xk]), float(row[yk]), float(row[ak]),
                              float(row['t']), int(row['lap']), rep))
            except (TypeError, ValueError):
                continue
    if not poses:
        print('no usable %s/%s/%s samples in %s' % (xk, yk, ak, args.csv))
        return 2
    print('')
    print('%d poses from %s (%s columns)' % (len(poses), args.csv, args.pose))

    outlines = [rl.body_outline(x, y, a, args.body_length, args.body_width, n=10)
                for x, y, a, _, _, _ in poses]
    result = {'world': args.world, 'csv': args.csv, 'pose_source': args.pose,
              'world_to_map': list(T), 'frame': 'map',
              'samples': len(poses), 'body_length': args.body_length,
              'body_width': args.body_width, 'obstacles': []}
    worst = None
    for o in obs:
        corners = box_corners(o)
        best = (1e9, None)
        for poly, (x, y, a, t, lap, rep) in zip(outlines, poses):
            if math.hypot(x - o['x'], y - o['y']) > 3.0:
                continue
            dx = np.maximum(np.abs(poly[:, 0] - o['x']) - o['sx'] / 2.0, 0.0)
            dy = np.maximum(np.abs(poly[:, 1] - o['y']) - o['sy'] / 2.0, 0.0)
            d1 = float(np.sqrt(dx ** 2 + dy ** 2).min())
            d2 = float(np.sqrt(((corners[:, None, :] - poly[None, :, :]) ** 2)
                               .sum(axis=2)).min())
            d = min(d1, d2)
            if d < best[0]:
                best = (d, {'t': t, 'lap': lap, 'x': x, 'y': y, 'yaw': a,
                            'reported_clear': rep})
        rep = None if best[1] is None else best[1].get('reported_clear')
        entry = {'name': o['name'], 'x': o['x'], 'y': o['y'],
                 'sx': o['sx'], 'sy': o['sy'],
                 'min_distance_m': None if best[1] is None else best[0],
                 'reported_clear_at_min_m': rep,
                 'plan_vs_measured_gap_m': (None if (rep is None or best[1] is None)
                                            else abs(best[0] - rep)),
                 'at': best[1], 'contact': bool(best[1] is not None and best[0] <= 0.0)}
        result['obstacles'].append(entry)
        if best[1] is None:
            print('  %-24s never came within 3 m of the car' % o['name'])
            continue
        print('  %-24s min body distance %.4f m at t=%.2f s (lap %d), planner reported %s m'
              ' (gap %s m)%s'
              % (o['name'], best[0], best[1]['t'], best[1]['lap'],
                 'n/a' if rep is None else '%.4f' % rep,
                 'n/a' if entry['plan_vs_measured_gap_m'] is None
                 else '%.4f' % entry['plan_vs_measured_gap_m'],
                 '   *** CONTACT ***' if entry['contact'] else ''))
        if worst is None or best[0] < worst[0]:
            worst = (best[0], o['name'])
    result['worst'] = {'distance_m': worst[0], 'obstacle': worst[1]} if worst else None
    result['any_contact'] = any(e['contact'] for e in result['obstacles'])
    gaps = [e['plan_vs_measured_gap_m'] for e in result['obstacles']
            if e['plan_vs_measured_gap_m'] is not None]
    result['plan_vs_measured_gap_max_m'] = max(gaps) if gaps else None
    result['plan_vs_measured_gap_mean_m'] = (sum(gaps) / len(gaps)) if gaps else None
    print('')
    if worst:
        print('closest approach overall: %.4f m at %s' % (worst[0], worst[1]))
    print('contact: %s' % ('YES' if result['any_contact'] else 'no'))
    if args.out:
        with open(args.out, 'w') as fh:
            json.dump(result, fh, indent=2, default=str)
        print('wrote %s' % args.out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
