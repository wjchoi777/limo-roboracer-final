#!/usr/bin/env python3
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
sys.path.insert(0, RACE)
sys.path.insert(0, os.path.join(RACE, 'localization'))
sys.path.insert(0, os.path.join(os.path.dirname(RACE), 'diag'))
import diaglib
import launch_amcl as la

import rclpy
from std_srvs.srv import Empty


def main():
    ap = diaglib.base_parser('send /initialpose once to re-seed AMCL after the car was lifted '
                             'and put back: saved start pose by default, or --pose x,y,yaw')
    ap.add_argument('--map-name', default='track_real', help='map directory under real/race/maps')
    ap.add_argument('--pose', default=None, help='x,y,yaw in the map frame instead of start_pose.yaml')
    ap.add_argument('--search', action='store_true',
                    help='match the laser against the map first; fall back to the saved pose')
    ap.add_argument('--search-wait', type=float, default=5.0,
                    help='seconds to wait for a scan when --search is given')
    ap.add_argument('--cov', default=None,
                    help='xx,yy,aa covariance (default amcl.initial_cov_* from the config)')
    ap.add_argument('--wait', type=float, default=8.0,
                    help='seconds to wait for /amcl_pose to reflect the new seed')
    ap.add_argument('--nomotion', type=int, default=3,
                    help='request this many stationary AMCL updates after seeding (0 = none)')
    args = ap.parse_args()
    if not args.logdir:
        args.logdir = os.path.join(os.path.dirname(RACE), '..', 'logs', 'tmp', 'set_initialpose')
    session = diaglib.Session(args, 'set_initialpose')
    acfg = session.cfg.get('race', {}).get('localization', {}).get('amcl', {})
    map_dir = os.path.join(la.MAPS_DIR, args.map_name)
    pose, src = la.read_start_pose(map_dir, args.pose)
    if src.startswith('default'):
        print('no start_pose.yaml in %s and no --pose given; refusing to seed the map origin' % map_dir)
        return 2
    if args.cov:
        cov = [float(v) for v in args.cov.split(',')]
        if len(cov) != 3:
            print('--cov needs xx,yy,aa')
            return 2
    else:
        cov = [float(acfg.get('initial_cov_xx', 0.05)), float(acfg.get('initial_cov_yy', 0.05)),
               float(acfg.get('initial_cov_aa', 0.03))]
    print('initial pose (%.3f, %.3f, %.3f rad) from %s, cov %s' % (pose[0], pose[1], pose[2], src, cov))

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    diaglib.interrupt_on_signals()
    node = la.LocCheck(session.sim)
    rc = 1
    try:
        if args.search and not args.pose:
            scfg = la.rz.config(session.cfg.get('race', {}).get('localization', {})
                                .get('search', {}))
            scan_topic = session.cfg.get('topics', {}).get('scan', '/scan')
            found = la.search_start_pose(session, node, map_dir,
                                         os.path.join(map_dir, 'map.yaml'), scan_topic,
                                         scfg, float(args.search_wait))
            if found.get('ok'):
                pose = found['pose']
                src = 'laser matched the map at path index %d' % found['idx']
                print('laser match: (%.3f, %.3f, %.3f rad), path index %d, cost %.3f m, '
                      'margin %.3f m' % (pose[0], pose[1], pose[2], found['idx'],
                                         found['cost'], found['margin']))
            else:
                print('laser match did not place the car: %s' % found.get('why', ''))
                print('  falling back to the saved start pose - put the car on the start mark.')
        t0 = time.time()
        while time.time() - t0 < 3.0 and node.init_pub.get_subscription_count() == 0:
            rclpy.spin_once(node, timeout_sec=0.1)
        n_sub = node.init_pub.get_subscription_count()
        if n_sub == 0:
            print('nobody subscribes to /initialpose: is AMCL running?')
            return 1
        sent_at = node.get_clock().now().nanoseconds * 1e-9
        before = node.pose_count
        node.send_initial(pose, cov)
        print('sent /initialpose to %d subscriber%s' % (n_sub, '' if n_sub == 1 else 's'))
        client = node.create_client(Empty, '/request_nomotion_update')
        requested = 0
        t1 = time.time()
        fresh = None
        while time.time() - t1 < args.wait:
            rclpy.spin_once(node, timeout_sec=0.1)
            if requested < args.nomotion and client.service_is_ready() and time.time() - t1 > 0.5 * (requested + 1):
                client.call_async(Empty.Request())
                requested += 1
            if node.pose_count > before and node.pose is not None:
                st = node.pose.header.stamp
                if st.sec + st.nanosec * 1e-9 >= sent_at - 0.5:
                    fresh = node.pose
                    if requested >= args.nomotion or not client.service_is_ready():
                        break
        if fresh is None:
            print('FAILED: no new /amcl_pose within %.1f s (%d stationary updates requested)'
                  % (args.wait, requested))
            return 1
        p = fresh.pose.pose.position
        c = fresh.pose.covariance
        got, age = node.map_tf_age()
        err = math.hypot(p.x - pose[0], p.y - pose[1])
        print('amcl pose (%.3f, %.3f), %.3f m from the seed; covariance xx %.4f yy %.4f aa %.4f; '
              '%d stationary updates requested'
              % (p.x, p.y, err, c[0], c[7], c[35], requested))
        if got is not None:
            print('map -> base_link (%.3f, %.3f, %.3f rad), age %.3f s' % (got[0], got[1], got[2], age))
        limit_xy = float(session.cfg.get('race', {}).get('selfcheck', {}).get('cov_xy_max', 0.25))
        limit_aa = float(session.cfg.get('race', {}).get('selfcheck', {}).get('cov_yaw_max', 0.2))
        ok = c[0] <= limit_xy and c[7] <= limit_xy and c[35] <= limit_aa
        print('%s: covariance %s the self check limits (xy %.2f, yaw %.2f)'
              % ('PASS' if ok else 'WARN', 'within' if ok else 'above', limit_xy, limit_aa))
        rc = 0 if ok else 3
    except KeyboardInterrupt:
        print('interrupted')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
