#!/usr/bin/env python3
"""Install and remove the static boxes on a lap schedule, in one continuous run.

The official qualification runs Q1 -> buffer lap (boxes go in) -> Q2 -> buffer lap
(boxes come out) -> Q3 without restarting the car, so this mover reproduces the
whole sequence against a single race node: the boxes start 1000 m away, come to
their rule-compliant positions during the first buffer lap and leave during the
second, and every move happens while the car is at least --far-m away.

usage: qual_sequence.py --pattern qual --meta <world json> [--install-lap 4]
                        [--remove-lap 8] [--far-m 8] [--duration 900]
"""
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

AWAY_M = 1000.0


class Sequencer(Node):
    def __init__(self, T_world_map, T_map_world, car='limo'):
        super().__init__('qual_sequence')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.T_world_map = T_world_map
        self.T_map_world = T_map_world
        self.car = car
        self.ego_xy = None
        self.model_xy = {}
        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.create_subscription(ModelStates, '/gazebo/model_states',
                                 self.on_state, qos_profile_sensor_data)

    def on_state(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            m = rl.se2_compose(self.T_map_world,
                               (pose.position.x, pose.position.y,
                                rl.yaw_from_quat(pose.orientation)))
            self.model_xy[name] = (m[0], m[1])
            if name == self.car:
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

    def place_confirmed(self, name, mx, my, tries=6, tol=0.5):
        for _ in range(max(1, tries)):
            self.place(name, mx, my)
            for _ in range(6):
                rclpy.spin_once(self, timeout_sec=0.05)
            here = self.model_xy.get(name)
            if here is not None and math.hypot(here[0] - mx, here[1] - my) <= tol:
                return True
        return False

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9


def statics_from_args(args):
    if args.meta:
        with open(args.meta) as fh:
            meta = json.load(fh)
        statics = meta.get('statics') or []
        if statics:
            return statics, meta.get('map_name', 'sim_track')
        if args.index is None:
            raise SystemExit('%s has no statics; pass --index and --name' % args.meta)
    if not args.index or not args.name:
        raise SystemExit('pass --meta with statics, or --index and --name')
    with open(args.index) as fh:
        idx = json.load(fh)
    want = args.name
    for entry in idx.get('worlds', []):
        if entry.get('name') == want:
            statics = []
            for i, o in enumerate(entry.get('obstacles', []), start=1):
                statics.append(dict(name='gen_obstacle_%d' % i, x=float(o['x']),
                                    y=float(o['y']), size=float(o.get('size', 0.3))))
            return statics, idx.get('map_name', 'sim_track')
    raise SystemExit('no world named %s in %s' % (want, args.index))


def main():
    ap = argparse.ArgumentParser(description='install and remove static boxes on a lap schedule')
    ap.add_argument('--pattern', default='qual', choices=['qual'])
    ap.add_argument('--meta', default=None)
    ap.add_argument('--index', default=None)
    ap.add_argument('--name', default=None)
    ap.add_argument('--map-name', default=None)
    ap.add_argument('--install-lap', type=int, default=4)
    ap.add_argument('--remove-lap', type=int, default=8)
    ap.add_argument('--far-m', type=float, default=8.0)
    ap.add_argument('--duration', type=float, default=900.0)
    ap.add_argument('--rate', type=float, default=5.0)
    ap.add_argument('--car', default='limo')
    args = ap.parse_args()

    statics, meta_map = statics_from_args(args)
    if not statics:
        print('no static boxes to sequence')
        return 2
    map_name = args.map_name or meta_map
    data, field, T_map_world, T_world_map = load_path_and_transform(map_name)
    P = data['path_xy']
    ds = data['path_ds']
    total = float(ds.sum())
    n = len(P)
    print('pattern %s: %d boxes, install on lap %d, remove on lap %d, far %.1f m, lap %.2f m'
          % (args.pattern, len(statics), args.install_lap, args.remove_lap, args.far_m, total))
    for o in statics:
        print('  %s target (%.2f, %.2f) size %.3f' % (o['name'], o['x'], o['y'],
                                                      float(o.get('size', 0.0))))

    rclpy.init()
    node = Sequencer(list(T_world_map), list(T_map_world), car=args.car)
    if not node.wait(25.0):
        print('/gazebo/set_entity_state never appeared')
        node.destroy_node()
        rclpy.shutdown()
        return 2

    for _ in range(40):
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.model_xy:
            break
    parked = 0
    for o in statics:
        if node.place_confirmed(o['name'], float(o['x']) + AWAY_M, float(o['y']) + AWAY_M):
            parked += 1
        else:
            print('  %s did not move; /gazebo/model_states says %s'
                  % (o['name'], node.model_xy.get(o['name'])))
    if parked != len(statics):
        print('only %d/%d boxes parked; refusing to start a Q1 that is not clean'
              % (parked, len(statics)))
        node.destroy_node()
        rclpy.shutdown()
        return 2
    print('service is up, %d boxes parked %.0f m away, watching for %.0f s'
          % (parked, AWAY_M, args.duration))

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
    phase = 'Q1'
    installed = removed = False
    moves = 0
    events = []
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
            lap = int(travel // total) + 1
            if pending is None and not installed and lap >= args.install_lap:
                pending = ('install', {o['name']: (float(o['x']), float(o['y'])) for o in statics})
                phase = 'buffer (installing)'
                print('  %6.1f s  lap %d buffer: installing %d boxes' % (t, lap, len(statics)))
            if pending is None and installed and not removed and lap >= args.remove_lap:
                pending = ('remove', {o['name']: (float(o['x']) + AWAY_M, float(o['y']) + AWAY_M)
                                      for o in statics})
                phase = 'buffer (removing)'
                print('  %6.1f s  lap %d buffer: removing %d boxes' % (t, lap, len(statics)))
            if pending:
                kind, targets = pending
                done = []
                for name, target in targets.items():
                    ref = target if kind == 'install' else \
                        next((float(o['x']), float(o['y'])) for o in statics if o['name'] == name)
                    d = math.hypot(node.ego_xy[0] - ref[0], node.ego_xy[1] - ref[1])
                    if d < args.far_m:
                        continue
                    if node.place_confirmed(name, target[0], target[1]):
                        moves += 1
                        done.append(name)
                        print('  %6.1f s  %s %s, car %.1f m away'
                              % (t, name, kind + 'ed', d))
                for name in done:
                    targets.pop(name)
                if not targets:
                    if kind == 'install':
                        installed = True
                        phase = 'Q2'
                    else:
                        removed = True
                        phase = 'Q3'
                    events.append((round(t, 1), kind, lap))
                    pending = None
                    print('  %6.1f s  lap %d: %s complete, phase %s' % (t, lap, kind, phase))
            if t - last_log >= 5.0:
                last_log = t
                print('  %6.1f s  travel %.1f m (lap %d), phase %s, %d moves'
                      % (t, travel, lap, phase, moves))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('done: %d moves, installed=%s removed=%s, laps %d, events %s'
          % (moves, installed, removed, lap, events))
    return 0 if installed and removed else 1


if __name__ == '__main__':
    sys.exit(main())
