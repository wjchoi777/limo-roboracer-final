#!/usr/bin/env python3
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'diag'))
import diaglib
import racelib as rl
import map_session

import rclpy
import rclpy.executors
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException

CONFIG_DIR = os.path.join(HERE, 'config')
MAPS_DIR = os.path.join(HERE, 'maps')
MIN_STEP = 0.05
SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)


def spawn(args, log_path, env=None):
    fh = open(log_path, 'ab')
    return subprocess.Popen(args, stdout=fh, stderr=subprocess.STDOUT,
                            preexec_fn=os.setsid, env=env), fh


def stop(proc_fh):
    proc, fh = proc_fh
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=8)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                proc.wait(timeout=5)
            except Exception:
                pass
    try:
        fh.close()
    except Exception:
        pass


def call_service(name, srv_type, payload, timeout=30):
    cmd = ['ros2', 'service', 'call', name, srv_type, payload]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.returncode == 0, (r.stdout or '') + (r.stderr or '')
    except subprocess.TimeoutExpired:
        return False, 'timed out after %.0fs' % timeout


class TrajRecorder(Node):
    def __init__(self, session, odom_topic, use_sim_time):
        super().__init__('mapping_real_recorder')
        if use_sim_time:
            self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.session = session
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.pts = []
        self.odom_pts = []
        self.odom = None
        self.odom_count = 0
        self.first = None
        self.last = None
        self.create_subscription(Odometry, odom_topic, self.on_odom, SENSOR_QOS)

    def on_odom(self, msg):
        self.odom = msg
        self.odom_count += 1

    def odom_pose(self):
        if self.odom is None:
            return None
        p = self.odom.pose.pose.position
        return [float(p.x), float(p.y), float(rl.yaw_from_quat(self.odom.pose.pose.orientation))]

    def map_pose(self):
        try:
            tr = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None
        t = tr.transform.translation
        return [float(t.x), float(t.y), float(rl.yaw_from_quat(tr.transform.rotation))]

    def tick(self):
        mp = self.map_pose()
        if mp is None:
            return
        if self.first is None:
            self.first = {'map': mp, 'odom': self.odom_pose()}
        self.last = {'map': mp, 'odom': self.odom_pose()}
        if self.pts:
            px, py = self.pts[-1][0], self.pts[-1][1]
            if (mp[0] - px) ** 2 + (mp[1] - py) ** 2 < MIN_STEP ** 2:
                return
        self.pts.append(mp)
        op = self.odom_pose()
        if op is not None:
            self.odom_pts.append(op)


def postprocess_map(session, map_stem, cfg, log):
    yaml_path = map_stem + '.yaml'
    free, occ, res, origin, image_path = rl.load_map(yaml_path)
    mcfg = cfg.get('race', {}).get('map', {})
    raw = rl.load_pgm(image_path)
    rl.save_pgm(session.path('map_before.pgm'), raw)
    cleaned, removed = rl.remove_detached_blobs(
        occ, res,
        min_area_m2=float(mcfg.get('blob_min_area_m2', 0.10)),
        attach_dist_m=float(mcfg.get('blob_attach_dist_m', 0.12)))
    out = raw.copy()
    dropped = occ & ~cleaned
    out[dropped] = 254.0
    rl.save_pgm(session.path('map_after.pgm'), out)
    if removed:
        log('map cleanup: removed %d detached occupied blobs' % len(removed))
        for r in removed:
            log('  blob area %.3f m2, %s%.2f m from the main wall structure, centre px %s'
                % (r['area_m2'], '>=' if r.get('gap_saturated') else '',
                   r['gap_to_main_m'], [round(v, 1) for v in r['centre_px']]))
        rl.save_pgm(image_path, out)
        log('map cleanup: wrote the cleaned image back to %s' % image_path)
    else:
        log('map cleanup: no detached blob exceeded the removal rule, map left as saved')
    return {
        'resolution': res,
        'origin': list(origin),
        'free_cells': int(free.sum()),
        'occupied_cells_before': int(occ.sum()),
        'occupied_cells_after': int(cleaned.sum()),
        'removed_blobs': removed,
        'image': image_path,
    }


def main():
    ap = diaglib.base_parser('Cartographer mapping for the real track, map coordinates only')
    ap.add_argument('--map-name', default='track', help='map directory under real/race/maps')
    ap.add_argument('--odom-topic', default=None,
                    help='odometry topic for Cartographer (default: /odom/filtered if present)')
    ap.add_argument('--duration', type=float, default=None,
                    help='stop automatically after this many seconds instead of waiting for Ctrl+C')
    ap.add_argument('--no-precompute', action='store_true', help='skip the path build at the end')
    ap.add_argument('--fast-precompute', action='store_true', help='run precompute_real with --fast')
    ap.add_argument('--resolution', type=float, default=None, help='occupancy grid resolution')
    args = ap.parse_args()
    map_dir = os.path.join(MAPS_DIR, args.map_name)
    if args.timeout is None:
        args.timeout = 1800.0
    session = diaglib.Session(args, 'mapping_real')
    mapping_generation = None
    if not session.sim:
        mapping_generation = map_session.begin_mapping(map_dir)['generation']

    cfg = session.cfg
    topics = cfg.get('topics', {})
    res = args.resolution or float(cfg.get('race', {}).get('map', {}).get('resolution', 0.05))
    os.makedirs(map_dir, exist_ok=True)
    map_stem = os.path.join(map_dir, 'map')
    pbstream = map_stem + '.pbstream'

    odom_topic = args.odom_topic
    use_sim_time = bool(session.sim)
    sim_args = ['-p', 'use_sim_time:=true'] if use_sim_time else []

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    probe = rclpy.create_node('mapping_real_probe')
    if use_sim_time:
        probe.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    t_end = time.time() + 5.0
    while time.time() < t_end:
        rclpy.spin_once(probe, timeout_sec=0.2)
    if odom_topic is None:
        odom_topic, wanted = diaglib.pick_odom_topic(probe, topics)
        if odom_topic not in wanted:
            print('none of %s is published, Cartographer will use %s'
                  % (', '.join(wanted), odom_topic))
        else:
            print('Cartographer will use %s' % odom_topic)
    scan_topic = topics.get('scan', '/scan')
    if diaglib.find_topic_of_type(probe, 'sensor_msgs/msg/LaserScan', (scan_topic,)) is None:
        session.note_missing(scan_topic, 'no publisher, cannot map')
        probe.destroy_node()
        rclpy.shutdown()
        return 2
    probe.destroy_node()

    carto_log = session.path('cartographer.log')
    grid = spawn(['ros2', 'run', 'cartographer_ros', 'cartographer_occupancy_grid_node',
                  '-resolution', str(res), '-publish_period_sec', '1.0',
                  '--ros-args'] + sim_args, carto_log)
    carto = spawn(['ros2', 'run', 'cartographer_ros', 'cartographer_node',
                   '-configuration_directory', CONFIG_DIR,
                   '-configuration_basename', 'limo_2d_real.lua',
                   '--ros-args', '--log-level', 'warn',
                   '-r', 'scan:=%s' % scan_topic,
                   '-r', 'odom:=%s' % odom_topic] + sim_args, carto_log)
    time.sleep(4.0)

    node = TrajRecorder(session, odom_topic, use_sim_time)
    stopping = {'now': False}

    def on_sig(signum, frame):
        stopping['now'] = True
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    bar = '=' * 72
    print('')
    print(bar)
    if args.duration:
        print('  MAPPING - driving for %.0f s, map frame trajectory recorded every %.0f cm'
              % (args.duration, MIN_STEP * 100))
    else:
        print('  MAPPING - drive one lap with teleop, then press Ctrl+C here')
    print('  scan %s   odom %s   resolution %.3f m' % (scan_topic, odom_topic, res))
    print(bar)
    print('')
    sys.stdout.flush()

    t0 = time.time()
    deadline = t0 + args.duration if args.duration else None
    last_report = 0.0
    try:
        while not stopping['now']:
            rclpy.spin_once(node, timeout_sec=0.05)
            node.tick()
            now = time.time()
            if deadline and now >= deadline:
                break
            if session.expired():
                print('TIMEOUT: overall limit %.0fs reached' % session.timeout)
                break
            if now - last_report > 10.0:
                last_report = now
                length = 0.0
                if len(node.pts) > 1:
                    p = np.asarray(node.pts)[:, :2]
                    length = float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())
                print('  %5.0f s  map-frame points %4d  trajectory %6.2f m  odom msgs %d'
                      % (now - t0, len(node.pts), length, node.odom_count))
                sys.stdout.flush()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

    pts = np.asarray(node.pts, dtype=np.float64) if node.pts else np.zeros((0, 3))
    odom_pts = np.asarray([p for p in node.odom_pts], dtype=np.float64) if node.odom_pts else np.zeros((0, 3))
    first, last = node.first, node.last
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

    report = {'model': session.model, 'hostname': session.host, 'config': session.cfg_path,
              'date': time.strftime('%Y-%m-%dT%H:%M:%S'), 'sim': session.sim,
              'scan_topic': scan_topic, 'odom_topic': odom_topic, 'resolution': res,
              'map_dir': map_dir, 'duration_s': time.time() - t0,
              'map_frame_points': int(len(pts))}

    traj_npy = os.path.join(map_dir, 'map_traj.npy')
    length = 0.0
    if len(pts) >= 20:
        np.save(traj_npy, pts)
        length = float(np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1).sum())
        gap = float(np.hypot(*(pts[-1, :2] - pts[0, :2])))
        print('recorded %d map-frame points, %.2f m, closure gap %.2f m -> %s'
              % (len(pts), length, gap, traj_npy))
        report.update({'traj_npy': traj_npy, 'traj_length_m': length, 'traj_closure_gap_m': gap})
    else:
        print('WARNING: only %d map-frame points, not saving a trajectory seed' % len(pts))
        report['traj_npy'] = None

    ok_fin, out_fin = call_service('/finish_trajectory',
                                   'cartographer_ros_msgs/srv/FinishTrajectory',
                                   '{trajectory_id: 0}')
    print('finish_trajectory: %s' % ('ok' if ok_fin else 'FAILED'))
    if not ok_fin:
        print(out_fin.strip()[-400:])
    ok_ws, out_ws = call_service('/write_state', 'cartographer_ros_msgs/srv/WriteState',
                                 "{filename: '%s', include_unfinished_submaps: true}" % pbstream)
    have_pb = os.path.isfile(pbstream)
    print('write_state: %s (%s)' % ('ok' if ok_ws and have_pb else 'FAILED', pbstream))
    if not have_pb:
        print(out_ws.strip()[-400:])
    report['pbstream'] = pbstream if have_pb else None

    print('saving map...')
    saver = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', map_stem,
                            '--ros-args', '-p', 'map_subscribe_transient_local:=false']
                           + sim_args, capture_output=True, text=True, timeout=120)
    have_map = (saver.returncode == 0 and os.path.isfile(map_stem + '.yaml')
                and os.path.isfile(map_stem + '.pgm'))
    stop(carto)
    stop(grid)
    if not have_map:
        print('MAP SAVE FAILED')
        print((saver.stdout or '') + (saver.stderr or ''))
        report['map_saved'] = False
        write_report(session, report)
        return 1
    report['map_saved'] = True
    print('map saved: %s.yaml' % map_stem)

    report['map'] = postprocess_map(session, map_stem, cfg, print)

    start_pose = {
        'map_name': args.map_name,
        'created': time.strftime('%Y-%m-%dT%H:%M:%S'),
        'frame': 'map',
        'mapping_start': {'map': first['map'] if first else None,
                          'odom': first['odom'] if first else None},
        'mapping_end': {'map': last['map'] if last else None,
                        'odom': last['odom'] if last else None},
        'race_initial': (first['map'] if first else [0.0, 0.0, 0.0]),
        'traj_length_m': length,
        'odom_topic': odom_topic,
        'note': 'race_initial is the pose to seed localization with when the robot '
                'starts where mapping started',
    }
    sp_path = os.path.join(map_dir, 'start_pose.yaml')
    with open(sp_path, 'w') as fh:
        yaml.safe_dump(start_pose, fh, sort_keys=False)
    print('start pose written: %s' % sp_path)
    report['start_pose'] = sp_path
    if len(odom_pts):
        np.save(os.path.join(map_dir, 'map_traj_odom.npy'), odom_pts)

    if not session.sim:
        try:
            map_session.mapping_saved(map_dir, mapping_generation)
        except (OSError, ValueError, RuntimeError) as exc:
            report['map_saved'] = False
            report['why'] = str(exc)
            write_report(session, report)
            print('MAPPING FAILED: %s; no previous path is authorized' % exc)
            return 1
    write_report(session, report)

    if args.no_precompute:
        print('')
        print('next:  python3 real/race/precompute_real.py --map-name %s' % args.map_name)
        return 0

    print('')
    print('building the global path...')
    cmd = [sys.executable, os.path.join(HERE, 'precompute_real.py'),
           '--map-name', args.map_name, '--logdir', session.logdir]
    if args.model:
        cmd += ['--model', args.model]
    if args.config:
        cmd += ['--config', args.config]
    if session.sim:
        cmd += ['--sim', '--yes']
    if args.fast_precompute:
        cmd += ['--fast']
    pc = subprocess.run(cmd)
    if pc.returncode != 0:
        print('')
        print('PATH BUILD FAILED - run it yourself:')
        print('  python3 real/race/precompute_real.py --map-name %s' % args.map_name)
        return 1
    print('')
    print('next:  python3 real/race/localization/launch_amcl.py --map-name %s' % args.map_name)
    return 0


def write_report(session, r):
    with open(session.path('mapping_real.json'), 'w') as fh:
        json.dump(r, fh, indent=2, default=str)
    f = diaglib.fmt
    L = ['# mapping_real - %s @ %s' % (r['model'], r['hostname']), '',
         '- date: %s' % r['date'],
         '- config: `%s`' % r['config'],
         '- sim: %s, scan `%s`, odom `%s`, resolution %s m'
         % (r['sim'], r['scan_topic'], r['odom_topic'], f(r['resolution'])),
         '- mapping ran %s s' % f(r.get('duration_s'), 1),
         '- map directory: `%s`' % r['map_dir'], '']
    L.append('## trajectory (map frame)')
    L.append('')
    if r.get('traj_npy'):
        L.append('- %d points every 5 cm, length **%s m**, closure gap %s m'
                 % (r['map_frame_points'], f(r.get('traj_length_m'), 2),
                    f(r.get('traj_closure_gap_m'), 2)))
        L.append('- saved to `%s`' % r['traj_npy'])
    else:
        L.append('- **not saved**, only %d points recorded' % r['map_frame_points'])
    L.append('')
    L.append('## map')
    L.append('')
    L.append('- map_saver: %s' % ('ok' if r.get('map_saved') else '**FAILED**'))
    L.append('- pbstream: %s' % (('`%s`' % r['pbstream']) if r.get('pbstream') else '**not written**'))
    m = r.get('map') or {}
    if m:
        L.append('- resolution %s m, origin %s' % (f(m.get('resolution')), m.get('origin')))
        L.append('- free cells %s, occupied cells %s -> %s after cleanup'
                 % (m.get('free_cells'), m.get('occupied_cells_before'),
                    m.get('occupied_cells_after')))
        rem = m.get('removed_blobs') or []
        if rem:
            L.append('- removed %d detached occupied blobs (other-car ghosts):' % len(rem))
            for b in rem:
                L.append('  - %s m2, %s%s m from the main walls, centre px %s'
                         % (f(b['area_m2'], 4), '>=' if b.get('gap_saturated') else '',
                            f(b['gap_to_main_m'], 2),
                            [round(v, 1) for v in b['centre_px']]))
        else:
            L.append('- no detached blob matched the removal rule')
        L.append('- before/after images: `map_before.pgm`, `map_after.pgm` in this directory')
    L.append('')
    if r.get('start_pose'):
        L.append('- start pose: `%s`' % r['start_pose'])
        L.append('')
    with open(session.path('mapping_real.md'), 'w') as fh:
        fh.write('\n'.join(L))


if __name__ == '__main__':
    sys.exit(main())
