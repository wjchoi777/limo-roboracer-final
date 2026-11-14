#!/usr/bin/env python3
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

PATTERNS = {
    'lead03': dict(speed=0.30, kind='const'),
    'lead06': dict(speed=0.60, kind='const'),
    'lead095': dict(speed=0.95, kind='const'),
    'stopgo': dict(speed=0.60, kind='stopgo', go_s=6.0, stop_s=4.0),
    'final': dict(speed=0.80, kind='const', remove_half_lap=True),
}


class Rival(Node):
    def __init__(self, meta, car='limo'):
        super().__init__('vehicle_obstacle_mover')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.entity = meta['entity']
        self.T_world_map = meta['T_world_map']
        self.T_map_world = meta['T_map_world']
        self.car = car
        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.ego_xy = None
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

    def place(self, name, mx, my, yaw, z=0.125):
        req = SetEntityState.Request()
        w = rl.se2_compose(self.T_world_map, [float(mx), float(my), float(yaw)])
        req.state.name = name
        req.state.pose.position.x = float(w[0])
        req.state.pose.position.y = float(w[1])
        req.state.pose.position.z = float(z)
        _, _, qz, qw = rl.yaw_to_quat(float(w[2]))
        req.state.pose.orientation.z = qz
        req.state.pose.orientation.w = qw
        req.state.reference_frame = 'world'
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=1.0)
        return fut.done() and fut.result() is not None and fut.result().success

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9


def lateral_profile(data, statics, body_half_w):
    """Swerve the rival around each static box through the wider gap."""
    P, N = data['path_xy'], data['path_normals']
    n = len(P)
    ds = data['path_ds']
    s = np.concatenate([[0.0], np.cumsum(ds)])[:-1]
    off = np.zeros(n)
    for o in statics:
        want = 0.5 * float(o['size']) + body_half_w + 0.08
        side = 1.0 if float(o['gap_left']) >= float(o['gap_right']) else -1.0
        room = float(o['gap_left']) if side > 0 else float(o['gap_right'])
        target = side * min(want, max(room - body_half_w - 0.03, 0.0))
        target += float(o['lat'])
        i0 = int(o['idx'])
        ramp = 1.6
        for k in range(n):
            d = (s[k] - s[i0])
            if d > 0.5 * s[-1]:
                d -= s[-1] + ds[-1]
            elif d < -0.5 * s[-1]:
                d += s[-1] + ds[-1]
            a = abs(d)
            if a > ramp:
                continue
            w = 0.5 * (1.0 + math.cos(math.pi * a / ramp))
            if abs(target * w) > abs(off[k]):
                off[k] = target * w
    return off


def main():
    ap = argparse.ArgumentParser(description='drive a LIMO-sized rival car along the global path')
    ap.add_argument('--pattern', required=True)
    ap.add_argument('--meta', required=True)
    ap.add_argument('--map-name', default=None)
    ap.add_argument('--speed', type=float, default=None)
    ap.add_argument('--duration', type=float, default=900.0)
    ap.add_argument('--rate', type=float, default=20.0)
    ap.add_argument('--warmup', type=float, default=2.0)
    ap.add_argument('--car', default='limo')
    ap.add_argument('--remove-half-lap', action='store_true')
    ap.add_argument('--exit-after-failures', type=int, default=120,
                    help='stop when this many placements in a row fail (the sim went away)')
    ap.add_argument('--start-trigger-m', type=float, default=0.25,
                    help='hold the rival on its start line until the ego has moved this far')
    args = ap.parse_args()

    if args.pattern not in PATTERNS:
        print('unknown pattern %s (known: %s)' % (args.pattern, ', '.join(sorted(PATTERNS))))
        return 2
    spec = dict(PATTERNS[args.pattern])
    if args.speed is not None:
        spec['speed'] = args.speed
    with open(args.meta) as fh:
        meta = json.load(fh)
    map_name = args.map_name or meta.get('map_name', 'sim_track')
    data, field, T_map_world, T_world_map = load_path_and_transform(map_name)
    meta['T_world_map'] = list(T_world_map)
    meta['T_map_world'] = list(T_map_world)
    P, N = data['path_xy'], data['path_normals']
    H = data['path_heading']
    ds = data['path_ds']
    s_path = np.concatenate([[0.0], np.cumsum(ds)])[:-1]
    total = float(ds.sum())
    n = len(P)
    statics = meta.get('statics', [])
    off = lateral_profile(data, statics, 0.5 * float(meta.get('width', 0.31)))
    s0 = float(s_path[int(meta.get('start_idx', 0)) % n])
    remove = bool(args.remove_half_lap or spec.get('remove_half_lap'))

    print('pattern %s: %.2f m/s %s, rival start s=%.2f m, %d static boxes, removal=%s'
          % (args.pattern, spec['speed'], spec['kind'], s0, len(statics), remove))

    rclpy.init()
    node = Rival(meta, car=args.car)
    if not node.wait(25.0):
        print('/gazebo/set_entity_state never appeared - is the rival world loaded?')
        node.destroy_node()
        rclpy.shutdown()
        return 2
    print('service is up, driving for %.0f s at %.0f Hz' % (args.duration, args.rate))

    def place_at(s):
        k = int(np.searchsorted(s_path, s % total) % n)
        o = float(off[k])
        return (P[k, 0] + N[k, 0] * o, P[k, 1] + N[k, 1] * o, float(H[k]), k)

    while node.now() <= 0.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    t0 = node.now()
    dt = 1.0 / args.rate
    next_t = 0.0
    ego_home = None
    ego_hits = 0
    armed = args.start_trigger_m <= 0.0
    sent = failed = 0
    run_failed = 0
    travel = 0.0
    ego_s = None
    ego_travel = 0.0
    ego_idx = None
    removed = False
    last_log = -10.0
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.002)
            t = node.now() - t0
            if t > args.duration:
                break
            if t < next_t:
                continue
            next_t = t + dt
            if not armed:
                if node.ego_xy is not None:
                    if ego_home is None:
                        ego_home = node.ego_xy
                        print('  ego home map (%.2f, %.2f), waiting for it to move %.2f m'
                              % (ego_home[0], ego_home[1], args.start_trigger_m))
                    else:
                        d = math.hypot(node.ego_xy[0] - ego_home[0],
                                       node.ego_xy[1] - ego_home[1])
                        ego_hits = ego_hits + 1 if d > args.start_trigger_m else 0
                        if t - last_log >= 5.0:
                            last_log = t
                            print('  %6.1f s  waiting: ego moved %.3f m (%d hits)' % (t, d, ego_hits))
                        if ego_hits >= 3:
                            armed = True
                            t0 = node.now()
                            next_t = 0.0
                            print('  ego moved %.3f m after %.1f s, rival starts now' % (d, t))
                            continue
                if not armed:
                    mx, my, myaw, k = place_at(s0)
                    if node.place(node.entity, mx, my, myaw,
                                  z=0.5 * float(meta.get('height', 0.25))):
                        sent += 1
                    continue
            te = max(0.0, t - args.warmup)
            if spec['kind'] == 'stopgo':
                period = spec['go_s'] + spec['stop_s']
                cycles, rem = divmod(te, period)
                travel = spec['speed'] * (cycles * spec['go_s'] + min(rem, spec['go_s']))
            else:
                travel = spec['speed'] * te
            mx, my, myaw, k = place_at(s0 + travel)
            if node.place(node.entity, mx, my, myaw, z=0.5 * float(meta.get('height', 0.25))):
                sent += 1
                run_failed = 0
            else:
                failed += 1
                run_failed += 1
                if args.exit_after_failures > 0 and run_failed >= args.exit_after_failures:
                    print('  %d placements in a row failed: the simulator is gone, stopping'
                          % run_failed)
                    break
            if node.ego_xy is not None:
                near = int(np.argmin(((P - np.array(node.ego_xy)) ** 2).sum(axis=1)))
                if ego_idx is not None:
                    step = (near - ego_idx) % n
                    if step > n // 2:
                        step -= n
                    ego_travel += step * (total / n)
                ego_idx = near
                ego_s = float(s_path[near])
            if remove and not removed and statics and travel >= 0.5 * total:
                for o in statics:
                    node.place(o['name'], P[0, 0] + 1000.0, P[0, 1] + 1000.0, 0.0, z=0.25)
                removed = True
                print('  %6.1f s  static obstacles removed (rival %.1f m, ego %.1f m, half lap %.1f m)'
                      % (t, travel, ego_travel, 0.5 * total))
            if t - last_log >= 2.0:
                last_log = t
                gap = float('nan')
                if ego_s is not None:
                    gap = (s_path[k] - ego_s) % total
                print('  %6.1f s  rival s=%7.2f idx=%4d off=%+.2f  ego s=%s  gap=%5.2f m  sent=%d failed=%d'
                      % (t, (s0 + travel) % total, k, off[k],
                         'n/a' if ego_s is None else '%7.2f' % ego_s, gap, sent, failed))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('done: %d placements sent, %d failed, rival travel %.1f m, removal=%s'
          % (sent, failed, travel, removed))
    return 0 if sent > 0 else 1


if __name__ == '__main__':
    sys.exit(main())
