#!/usr/bin/env python3
import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
sys.path.insert(0, RACE)
sys.path.insert(0, HERE)
import racelib as rl
from gen_worlds import load_path_and_transform

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SetEntityState


class Mover(Node):
    def __init__(self, entity, use_sim_time=True):
        super().__init__('dynamic_obstacle_mover')
        if use_sim_time:
            self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.entity = entity
        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')

    def wait(self, timeout=20.0):
        return self.cli.wait_for_service(timeout_sec=timeout)

    def place(self, x, y, yaw=0.0):
        req = SetEntityState.Request()
        req.state.name = self.entity
        req.state.pose.position.x = float(x)
        req.state.pose.position.y = float(y)
        req.state.pose.position.z = 0.25
        _, _, qz, qw = rl.yaw_to_quat(float(yaw))
        req.state.pose.orientation.z = qz
        req.state.pose.orientation.w = qw
        req.state.reference_frame = 'world'
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=1.0)
        return fut.done() and fut.result() is not None and fut.result().success


def pick_straight_index(data, span=40):
    k = np.abs(data['path_kappa'])
    n = len(k)
    ker = np.ones(span) / span
    sm = np.convolve(np.concatenate([k, k[:span]]), ker, mode='valid')[:n]
    return int(np.argmin(sm))


def traj_cross(data, idx, speed, amp, t):
    P, N = data['path_xy'], data['path_normals']
    period = 4.0 * amp / max(speed, 1e-3)
    ph = (t % period) / period
    lat = -amp + 4.0 * amp * ph if ph < 0.5 else amp - 4.0 * amp * (ph - 0.5)
    return P[idx, 0] + N[idx, 0] * lat, P[idx, 1] + N[idx, 1] * lat


def traj_follow(data, idx, speed, t):
    P = data['path_xy']
    ds = data['path_ds']
    s = np.concatenate([[0.0], np.cumsum(ds)])[:-1]
    total = float(ds.sum())
    target = (s[idx] + speed * t) % total
    j = int(np.searchsorted(s, target) % len(P))
    return P[j, 0], P[j, 1]


def traj_shuttle(data, idx, speed, amp, t):
    P = data['path_xy']
    ds = data['path_ds']
    s = np.concatenate([[0.0], np.cumsum(ds)])[:-1]
    total = float(ds.sum())
    period = 4.0 * amp / max(speed, 1e-3)
    ph = (t % period) / period
    off = -amp + 4.0 * amp * ph if ph < 0.5 else amp - 4.0 * amp * (ph - 0.5)
    target = (s[idx] + off) % total
    j = int(np.searchsorted(s, target) % len(P))
    return P[j, 0], P[j, 1]


def main():
    ap = argparse.ArgumentParser(description='move a Gazebo box to make a dynamic obstacle')
    ap.add_argument('--pattern', choices=['cross', 'follow', 'shuttle'], required=True)
    ap.add_argument('--map-name', default='sim_track')
    ap.add_argument('--meta', default=os.path.join(HERE, 'generated', 'dynamic.json'))
    ap.add_argument('--entity', default=None)
    ap.add_argument('--speed', type=float, default=None)
    ap.add_argument('--amp', type=float, default=0.8)
    ap.add_argument('--idx', type=int, default=None)
    ap.add_argument('--duration', type=float, default=240.0)
    ap.add_argument('--rate', type=float, default=20.0)
    ap.add_argument('--warmup', type=float, default=2.0)
    args = ap.parse_args()

    speed = args.speed
    if speed is None:
        speed = {'cross': 0.3, 'follow': 0.4, 'shuttle': 0.35}[args.pattern]
    with open(args.meta) as fh:
        meta = json.load(fh)
    entity = args.entity or meta['entity']
    T_world_map = meta['T_world_map']
    data, field, T_map_world, _ = load_path_and_transform(args.map_name)

    if args.idx is not None:
        idx = args.idx
    elif args.pattern == 'shuttle':
        idx = pick_straight_index(data)
    elif args.pattern == 'cross':
        idx = int(0.35 * len(data['path_xy']))
    else:
        idx = int(0.10 * len(data['path_xy']))
    print('pattern %s, entity %s, speed %.2f m/s, path index %d of %d'
          % (args.pattern, entity, speed, idx, len(data['path_xy'])))

    rclpy.init()
    node = Mover(entity)
    if not node.wait(25.0):
        print('/gazebo/set_entity_state never appeared - is the dynamic world loaded?')
        node.destroy_node()
        rclpy.shutdown()
        return 2
    print('service is up, moving for %.0f s at %.0f Hz' % (args.duration, args.rate))
    t0 = time.time()
    dt = 1.0 / args.rate
    sent = 0
    failed = 0
    try:
        while True:
            t = time.time() - t0
            if t > args.duration:
                break
            te = max(0.0, t - args.warmup)
            if args.pattern == 'cross':
                mx, my = traj_cross(data, idx, speed, args.amp, te)
            elif args.pattern == 'follow':
                mx, my = traj_follow(data, idx, speed, te)
            else:
                mx, my = traj_shuttle(data, idx, speed, args.amp, te)
            w = rl.se2_compose(T_world_map, [float(mx), float(my), 0.0])
            if node.place(w[0], w[1]):
                sent += 1
            else:
                failed += 1
            if sent and sent % 200 == 0:
                print('  %5.0f s  map (%.2f, %.2f)  sent %d  failed %d'
                      % (t, mx, my, sent, failed))
            time.sleep(max(0.0, dt - ((time.time() - t0) % dt)))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('done: %d placements sent, %d failed' % (sent, failed))
    return 0 if sent > 0 else 1


if __name__ == '__main__':
    sys.exit(main())
