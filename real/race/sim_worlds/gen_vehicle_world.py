#!/usr/bin/env python3
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
sys.path.insert(0, RACE)
sys.path.insert(0, HERE)
import racelib as rl
from gen_worlds import BASE_WORLD, MODEL, generate, load_path_and_transform, write_world

STATE_PLUGIN = """    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros>
        <namespace>/gazebo</namespace>
      </ros>
      <update_rate>50.0</update_rate>
    </plugin>
"""

CAR = """    <model name="%s">
      <static>true</static>
      <pose>%.6f %.6f %.6f 0 0 %.6f</pose>
      <link name="body">
        <collision name="collision">
          <geometry><box><size>%.3f %.3f %.3f</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>%.3f %.3f %.3f</size></box></geometry>
          <material>
            <ambient>0.1 0.6 0.2 1</ambient>
            <diffuse>0.1 0.6 0.2 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def main():
    ap = argparse.ArgumentParser(
        description='world with a LIMO-sized teleportable rival car and optional static boxes')
    ap.add_argument('--map-name', default='sim_track')
    ap.add_argument('--base-world', default=BASE_WORLD)
    ap.add_argument('--entity', default='mover_car')
    ap.add_argument('--statics', type=int, default=0)
    ap.add_argument('--seed', type=int, default=101)
    ap.add_argument('--length', type=float, default=0.37)
    ap.add_argument('--width', type=float, default=0.31)
    ap.add_argument('--height', type=float, default=0.25)
    ap.add_argument('--start-m', type=float, default=3.0,
                    help='rival start distance along the path from the ego start line')
    ap.add_argument('--out', required=True)
    args = ap.parse_args()

    if not os.path.isfile(args.base_world):
        print('base world not found: %s' % args.base_world)
        return 2
    data, field, T_map_world, T_world_map = load_path_and_transform(args.map_name)
    P, N = data['path_xy'], data['path_normals']
    ds = data['path_ds']
    mean_ds = float(ds.sum()) / len(P)

    obstacles = []
    if args.statics > 0:
        cfg = {'size_min': 0.20, 'size_max': 0.45, 'min_sep': 1.0, 'pass_width': 0.50,
               'wall_keep': 0.03, 'min_count': args.statics, 'max_count': args.statics,
               'start_guard_m': 3.0, 'mean_ds': mean_ds}
        for attempt in range(40):
            obstacles = generate(args.seed + 1000 * attempt, data, field, cfg)
            if len(obstacles) == args.statics:
                break
        if len(obstacles) != args.statics:
            print('could not place %d obstacles' % args.statics)
            return 2

    base_text = open(args.base_world).read()
    idx = base_text.rindex('</world>')
    blocks = []
    for k, o in enumerate(obstacles, start=1):
        w = rl.se2_compose(T_world_map, [o['x'], o['y'], 0.0])
        blocks.append(MODEL % (k, w[0], w[1], 0.0, o['size'], o['size'], o['size'], o['size']))
    i0 = int(round(args.start_m / mean_ds)) % len(P)
    heading = float(data['path_heading'][i0])
    w = rl.se2_compose(T_world_map, [float(P[i0, 0]), float(P[i0, 1]), heading])
    blocks.append(CAR % (args.entity, w[0], w[1], 0.5 * args.height, w[2],
                         args.length, args.width, args.height,
                         args.length, args.width, args.height))
    with open(args.out, 'w') as fh:
        fh.write(base_text[:idx] + STATE_PLUGIN + ''.join(blocks) + base_text[idx:])

    meta = {'world': args.out, 'entity': args.entity, 'map_name': args.map_name,
            'length': args.length, 'width': args.width, 'height': args.height,
            'start_idx': i0, 'start_m': args.start_m, 'mean_ds': mean_ds,
            'statics': [dict(name='gen_obstacle_%d' % k, **o)
                        for k, o in enumerate(obstacles, start=1)],
            'T_world_map': list(T_world_map), 'T_map_world': list(T_map_world)}
    with open(args.out.replace('.world', '.json'), 'w') as fh:
        json.dump(meta, fh, indent=2)
    print('wrote %s' % args.out)
    print('rival %s: %.2f x %.2f x %.2f m box at path index %d (%.1f m from the start line)'
          % (args.entity, args.length, args.width, args.height, i0, args.start_m))
    print('%d static boxes: %s' % (len(obstacles),
          ', '.join('idx %d lat %+.2f size %.2f gap %.2f'
                    % (o['idx'], o['lat'], o['size'], o['pass_width']) for o in obstacles)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
