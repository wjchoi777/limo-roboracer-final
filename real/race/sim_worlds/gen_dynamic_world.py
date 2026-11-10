#!/usr/bin/env python3
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(RACE))
sys.path.insert(0, RACE)
sys.path.insert(0, HERE)
import racelib as rl
from gen_worlds import load_path_and_transform, BASE_WORLD

STATE_PLUGIN = """    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros>
        <namespace>/gazebo</namespace>
      </ros>
      <update_rate>50.0</update_rate>
    </plugin>
"""

MOVER = """    <model name="%s">
      <static>true</static>
      <pose>%.6f %.6f 0.25 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>%.3f %.3f 0.5</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>%.3f %.3f 0.5</size></box></geometry>
          <material>
            <ambient>0.1 0.3 0.9 1</ambient>
            <diffuse>0.1 0.3 0.9 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def main():
    ap = argparse.ArgumentParser(
        description='world with libgazebo_ros_state.so plus one teleportable box')
    ap.add_argument('--map-name', default='sim_track')
    ap.add_argument('--base-world', default=BASE_WORLD)
    ap.add_argument('--entity', default='mover_1')
    ap.add_argument('--size', type=float, default=0.40)
    ap.add_argument('--park-idx', type=int, default=None,
                    help='path index to park the box at before the run starts')
    ap.add_argument('--out', default=os.path.join(HERE, 'generated', 'dynamic.world'))
    args = ap.parse_args()

    if not os.path.isfile(args.base_world):
        print('base world not found: %s' % args.base_world)
        return 2
    data, field, T_map_world, T_world_map = load_path_and_transform(args.map_name)
    P = data['path_xy']
    N = data['path_normals']
    i = args.park_idx if args.park_idx is not None else int(0.45 * len(P))
    lat = 1.6
    mx = P[i, 0] + N[i, 0] * lat
    my = P[i, 1] + N[i, 1] * lat
    w = rl.se2_compose(T_world_map, [float(mx), float(my), 0.0])

    text = open(args.base_world).read()
    idx = text.rindex('</world>')
    sz = args.size
    text = text[:idx] + STATE_PLUGIN + (MOVER % (args.entity, w[0], w[1],
                                                 sz, sz, sz, sz)) + text[idx:]
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, 'w') as fh:
        fh.write(text)
    meta = {'world': args.out, 'entity': args.entity, 'size': args.size,
            'park_idx': i, 'park_map': [float(mx), float(my)],
            'park_world': [float(w[0]), float(w[1])],
            'T_world_map': list(T_world_map), 'T_map_world': list(T_map_world),
            'map_name': args.map_name}
    with open(args.out.replace('.world', '.json'), 'w') as fh:
        json.dump(meta, fh, indent=2)
    print('wrote %s' % args.out)
    print('entity %s, %.2f m box, parked off-track at map (%.2f, %.2f) / world (%.2f, %.2f)'
          % (args.entity, args.size, mx, my, w[0], w[1]))
    print('the world now loads libgazebo_ros_state.so, so /gazebo/set_entity_state exists')
    return 0


if __name__ == '__main__':
    sys.exit(main())
