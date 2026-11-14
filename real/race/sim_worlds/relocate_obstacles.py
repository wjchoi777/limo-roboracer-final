#!/usr/bin/env python3
"""Move the static boxes to a new rule-compliant layout once per lap, far from the car."""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
sys.path.insert(0, RACE)
sys.path.insert(0, HERE)
import racelib as rl
from gen_worlds import load_path_and_transform

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState


class Relocator(Node):
    def __init__(self, T_world_map, T_map_world, car='limo'):
        super().__init__('relocate_obstacles')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.T_world_map = T_world_map
        self.T_map_world = T_map_world
        self.car = car
        self.ego_xy = None
        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.create_subscription(ModelStates, '/gazebo/model_states',
                                 self.on_state, qos_profile_sensor_data)

    def on_state(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            if name == self.car:
                m = rl.se2_compose(self.T_map_world,
                                   (pose.position.x, pose.position.y,
                                    rl.yaw_from_quat(pose.orientation)))
                self.ego_xy = (m[0], m[1])

    def wait(self, timeout=25.0):
        return self.cli.wait_for_service(timeout_sec=timeout)

    def place(self, name, mx, my, z=0.25):
        req = SetEntityState.Request()
        w = rl.se2_compose(self.T_world_map, [float(mx), float(my), 0.0])
        req.state.name = name
        req.state.pose.position.x = float(w[0])
        req.state.pose.position.y = float(w[1])
        req.state.pose.position.z = float(z)
        req.state.pose.orientation.w = 1.0
        req.state.reference_frame = 'world'
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=1.0)
        return fut.done() and fut.result() is not None and fut.result().success

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main():
    ap = argparse.ArgumentParser(description='relocate the static boxes every lap')
    ap.add_argument('--pattern', default='relocate')
    ap.add_argument('--meta', required=True)
    ap.add_argument('--map-name', default=None)
    ap.add_argument('--far-m', type=float, default=8.0,
                    help='only move a box when the car is this far from both positions')
    ap.add_argument('--duration', type=float, default=900.0)
    ap.add_argument('--rate', type=float, default=5.0)
    ap.add_argument('--car', default='limo')
    args = ap.parse_args()

    with open(args.meta) as fh:
        meta = json.load(fh)
    sets = meta.get('relocations') or []
    if not sets:
        print('the world meta has no relocation sets; regenerate with --relocations')
        return 2
    map_name = args.map_name or meta.get('map_name', 'sim_track')
    data, field, T_map_world, T_world_map = load_path_and_transform(map_name)
    P = data['path_xy']
    ds = data['path_ds']
    total = float(ds.sum())
    n = len(P)
    current = {o['name']: (float(o['x']), float(o['y'])) for o in meta['statics']}
    print('pattern %s: %d boxes, %d relocation sets, far %.1f m, lap %.2f m'
          % (args.pattern, len(current), len(sets), args.far_m, total))

    rclpy.init()
    node = Relocator(list(T_world_map), list(T_map_world), car=args.car)
    if not node.wait(25.0):
        print('/gazebo/set_entity_state never appeared')
        node.destroy_node()
        rclpy.shutdown()
        return 2
    print('service is up, watching for %.0f s at %.0f Hz' % (args.duration, args.rate))

    t0 = None
    while t0 is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.now() > 0.0:
            t0 = node.now()
    dt = 1.0 / args.rate
    next_t = 0.0
    ego_idx = None
    travel = 0.0
    lap = 0
    pending = None
    moves = 0
    last_log = -10.0
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            t = node.now() - t0
            if t > args.duration:
                break
            if t < next_t:
                continue
            next_t = t + dt
            if node.ego_xy is None:
                continue
            near = int(np.argmin(((P - np.array(node.ego_xy)) ** 2).sum(axis=1)))
            if ego_idx is not None:
                step = (near - ego_idx) % n
                if step > n // 2:
                    step -= n
                travel += step * (total / n)
            ego_idx = near
            want_lap = int(travel // total) + 1
            if pending is None and want_lap > lap and want_lap - 1 < len(sets):
                lap = want_lap
                pending = {o['name']: (float(o['x']), float(o['y']))
                           for o in sets[want_lap - 1]}
                print('  %6.1f s  lap %d: new layout queued %s'
                      % (t, lap, {k: (round(v[0], 2), round(v[1], 2))
                                  for k, v in pending.items()}))
            if pending:
                done = []
                for name, target in pending.items():
                    here = current[name]
                    d_now = math.hypot(node.ego_xy[0] - here[0], node.ego_xy[1] - here[1])
                    d_new = math.hypot(node.ego_xy[0] - target[0], node.ego_xy[1] - target[1])
                    if min(d_now, d_new) < args.far_m:
                        continue
                    if node.place(name, target[0], target[1]):
                        current[name] = target
                        moves += 1
                        done.append(name)
                        print('  %6.1f s  %s moved to (%.2f, %.2f), car %.1f / %.1f m away'
                              % (t, name, target[0], target[1], d_now, d_new))
                for name in done:
                    pending.pop(name)
                if not pending:
                    pending = None
            if t - last_log >= 5.0:
                last_log = t
                print('  %6.1f s  car travel %.1f m (lap %d), %d moves, pending %s'
                      % (t, travel, lap, moves, 'none' if not pending else list(pending)))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('done: %d relocations' % moves)
    return 0


if __name__ == '__main__':
    sys.exit(main())
