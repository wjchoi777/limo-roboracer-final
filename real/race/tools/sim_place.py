#!/usr/bin/env python3
import argparse
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
sys.path.insert(0, RACE)
import racelib as rl

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SetEntityState


def main(argv=None):
    ap = argparse.ArgumentParser(
        description='simulation only: move the spawned car onto a point of the global path')
    ap.add_argument('--map-name', default='sim_track')
    ap.add_argument('--entity', default='limo')
    ap.add_argument('--fraction', type=float, default=0.0,
                    help='position along the global path, 0..1')
    ap.add_argument('--lateral', type=float, default=0.0,
                    help='offset to the left of the path in m')
    ap.add_argument('--yaw-error', type=float, default=0.0, help='heading error in rad')
    ap.add_argument('--spawn-offset', type=float, default=None,
                    help='world y minus map y (default: read start_pose.yaml)')
    ap.add_argument('--timeout', type=float, default=30.0)
    args = ap.parse_args(argv)

    map_dir = os.path.join(RACE, 'maps', args.map_name)
    d = np.load(os.path.join(map_dir, 'global_path.npz'))
    xy, hd, nrm = d['path_xy'], d['path_heading'], d['path_normals']
    i = int(round(args.fraction * (len(xy) - 1))) % len(xy)
    p = xy[i] + nrm[i] * args.lateral
    yaw = float(hd[i]) + args.yaw_error
    off = args.spawn_offset
    if off is None:
        import yaml
        sp = yaml.safe_load(open(os.path.join(map_dir, 'start_pose.yaml')))
        m = (sp.get('mapping_start') or {}).get('map') or [0.0, 0.0, 0.0]
        o = (sp.get('mapping_start') or {}).get('odom') or [0.0, 0.0, 0.0]
        off = float(o[1]) - float(m[1])

    rclpy.init(args=None)
    node = Node('sim_place')
    cli = node.create_client(SetEntityState, '/gazebo/set_entity_state')
    t0 = time.time()
    while not cli.wait_for_service(timeout_sec=1.0):
        if time.time() - t0 > args.timeout:
            print('sim_place: /gazebo/set_entity_state never appeared')
            node.destroy_node()
            rclpy.shutdown()
            return 1
    req = SetEntityState.Request()
    req.state.name = args.entity
    req.state.reference_frame = 'world'
    req.state.pose.position.x = float(p[0])
    req.state.pose.position.y = float(p[1]) + float(off)
    req.state.pose.position.z = 0.05
    q = rl.yaw_to_quat(yaw)
    req.state.pose.orientation.x = float(q[0])
    req.state.pose.orientation.y = float(q[1])
    req.state.pose.orientation.z = float(q[2])
    req.state.pose.orientation.w = float(q[3])
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=args.timeout)
    res = fut.result()
    ok = bool(res and res.success)
    print('sim_place: %s at path %.3f -> map (%.3f, %.3f, %.3f rad), world y %+.3f: %s'
          % (args.entity, args.fraction, p[0], p[1], yaw, float(p[1]) + float(off),
             'ok' if ok else 'FAILED %s' % (getattr(res, 'status_message', '') if res else 'no response')))
    print('sim_place: initial pose %.4f,%.4f,%.5f' % (p[0], p[1], yaw))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
