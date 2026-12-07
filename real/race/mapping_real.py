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


def track_geometry(map_stem, traj_npy, cfg, sim, log):
    free, occ, res, origin, _ = rl.load_map(map_stem + '.yaml')
    body = cfg.get('body', {})
    lim = cfg.get('limits', {})
    pc = cfg.get('race', {}).get('path', {})
    traj = np.load(traj_npy)
    drivable = rl.drivable_mask(
        free, occ, res, origin, (float(traj[0, 0]), float(traj[0, 1])),
        hole_fill_max_m2=float(cfg.get('race', {}).get('map', {})
                               .get('hole_fill_max_m2', 1.2)),
        log=lambda *a: None)
    field = rl.WallField(drivable, res, origin, max_dist=4.0)
    seed = rl.traj_seed(traj_npy, field, log=lambda *a: None)
    margin = (float(body.get('half_width_plan_m', 0.155))
              + float(pc.get('safety_margin', 0.05)))
    est = rl.kappa_floor_estimate(
        seed, field, drivable, margin,
        step_m=float(pc.get('precheck_step_m', 0.03)),
        smooth_win=int(pc.get('smooth_win_center', 9)),
        window_m=float(pc.get('precheck_window_m', 0.18)), detail=True)
    detail = est.pop('detail', {})
    base_cap = min(float(lim.get('path_kappa_max', 1.40)),
                   float(lim.get('a_lat_max', 1.4))
                   / max(float(lim.get('speed_max_mps', 1.0)) ** 2, 1e-6))
    relaxed_cap = min(float(lim.get('path_kappa_max_relaxed', base_cap)),
                      float(cfg.get('vehicle', {}).get('kappa_max_theoretical', 2.16))
                      * float(pc.get('kappa_safety_frac', 0.92)),
                      float(cfg.get('race', {}).get('control', {}).get('kappa_max', 1e9)))
    cap, which = rl.pick_kappa_cap(est['kappa_min_est'], base_cap, relaxed_cap)
    safe = float(lim.get('track_width_min_verified_m', 0.0))
    body_l = float(body.get('sim_length_m' if sim else 'length_m', 0.322))
    body_w = float(body.get('sim_width_m' if sim else 'width_m', 0.220))
    wall_keep = float(pc.get('safety_margin', 0.05))
    narrow_w = float(lim.get('track_width_narrow_m', 1.05))
    narrow_k = float(lim.get('track_kappa_narrow', 0.6))
    fit = tight = None
    if len(detail):
        width = np.asarray(detail['width'], dtype=np.float64)
        kline = np.abs(np.asarray(detail['kappa_line'], dtype=np.float64))
        xyl = np.asarray(detail['xy'], dtype=np.float64)
        need = rl.swept_width(kline, body_l, body_w) + 2.0 * wall_keep
        room = width - need
        i = int(np.argmin(room))
        fit = {'room_min_m': float(room[i]), 'width_m': float(width[i]),
               'need_m': float(need[i]), 'kappa': float(kline[i]),
               'xy': [float(xyl[i, 0]), float(xyl[i, 1])]}
        bad = np.flatnonzero((width <= narrow_w) & (kline >= narrow_k))
        if len(bad):
            j = int(bad[np.argmax(kline[bad])])
            tight = {'width_m': float(width[j]), 'kappa': float(kline[j]),
                     'radius_m': float(1.0 / max(kline[j], 1e-6)),
                     'points': int(len(bad)),
                     'arc_m': float(len(bad)) * float(np.mean(
                         np.linalg.norm(np.diff(xyl, axis=0), axis=1))),
                     'xy': [float(xyl[j, 0]), float(xyl[j, 1])]}
    out = {
        'corridor_width_min_m': float(est['width_min_m']),
        'corridor_width_mean_m': float(est['width_mean_m']),
        'kappa_min_est': float(est['kappa_min_est']),
        'kappa_seed_center': float(est['kappa_seed_center']),
        'sharpest_xy': [float(v) for v in est['sharpest_xy']],
        'kappa_cap': float(cap),
        'kappa_cap_source': which,
        'width_verified_m': safe,
        'body_m': [body_l, body_w],
        'fit': fit,
        'tight': tight,
        'narrow_width_m': narrow_w,
        'narrow_kappa': narrow_k,
        'seconds': float(est['seconds']),
    }
    out['line'] = ('트랙 측정: 최소 통로 폭 %.2f m, 가장 급한 코너 추정 최소 곡률 %.3f 1/m '
                   '(%.2f, %.2f), 채택 곡률 상한 %.2f 1/m (%s)'
                   % (out['corridor_width_min_m'], out['kappa_min_est'],
                      out['sharpest_xy'][0], out['sharpest_xy'][1], cap, which))
    out['fail'] = None
    if fit is not None and fit['room_min_m'] < 0.0:
        out['fail'] = ('FAIL: 폭 %.2f m 구간(곡률 %.2f 1/m)에서 차체 선회 스윕 %.2f m + 벽 여유 '
                       '%.2f m 가 통로보다 %.2f m 넓다 (%.2f, %.2f) - 물리적으로 지나갈 수 없다'
                       % (fit['width_m'], fit['kappa'], fit['need_m'] - 2.0 * wall_keep,
                          2.0 * wall_keep, -fit['room_min_m'],
                          fit['xy'][0], fit['xy'][1]))
    warn = []
    if safe <= 0.0:
        warn.append('검증된 최소 안전 폭이 설정(limits.track_width_min_verified_m)에 없다 '
                    '- 이 트랙이 안전 범위인지 판단할 근거가 없다')
    elif out['corridor_width_min_m'] < safe:
        warn.append('WARNING: 최소 통로 폭 %.2f m 가 검증된 안전 폭 %.2f m 보다 좁다'
                    % (out['corridor_width_min_m'], safe))
    if tight is not None:
        warn.append('WARNING: 좁고 급한 구간 - 폭 %.2f m 에 곡률 %.2f 1/m (반경 %.2f m), '
                    '약 %.1f m 길이 (%.2f, %.2f). 이 조합에서 시뮬 완주율은 0/3 이었다'
                    % (tight['width_m'], tight['kappa'], tight['radius_m'],
                       tight['arc_m'], tight['xy'][0], tight['xy'][1]))
    out['warning'] = ' / '.join(warn) if warn else None
    out['warnings'] = warn
    if fit is not None:
        out['line'] += ', 선회 여유 최소 %.2f m' % fit['room_min_m']
    log(out['line'])
    if out['fail']:
        log('  ' + out['fail'])
    for w in warn:
        log('  ' + w)
    return out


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

    report['track'] = None
    if report.get('traj_npy'):
        try:
            report['track'] = track_geometry(map_stem, traj_npy, cfg, session.sim, print)
        except (OSError, ValueError, RuntimeError, IndexError) as exc:
            print('track measurement failed: %s' % exc)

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
        banner_track(report)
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
    print('')
    banner_track(report)
    if pc.returncode != 0:
        print('PATH BUILD FAILED - run it yourself:')
        print('  python3 real/race/precompute_real.py --map-name %s' % args.map_name)
        return 1
    print('next:  python3 real/race/localization/launch_amcl.py --map-name %s' % args.map_name)
    return 0


def banner_track(report):
    t = report.get('track')
    if not t:
        print('트랙 측정: 궤적이나 맵이 없어 통로 폭·곡률을 재지 못했다')
        return
    print(t['line'])
    if t.get('fail'):
        print('  ' + t['fail'])
    for w in (t.get('warnings') or ([t['warning']] if t.get('warning') else [])):
        print('  ' + w)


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
    t = r.get('track') or {}
    L.append('## track measured from this map')
    L.append('')
    if t:
        L.append('- %s' % t['line'])
        for w in (t.get('warnings') or ([t['warning']] if t.get('warning') else [])):
            L.append('- **%s**' % w)
        L.append('- corridor %s..%s m wide, centre line %s 1/m, measured in %s s'
                 % (f(t.get('corridor_width_min_m'), 2),
                    f(t.get('corridor_width_mean_m'), 2),
                    f(t.get('kappa_seed_center'), 3), f(t.get('seconds'), 2)))
        L.append('- verified safe corridor width in the config: %s m'
                 % (f(t.get('width_verified_m'), 2) if t.get('width_verified_m')
                    else 'not set'))
        fit = t.get('fit') or {}
        if fit:
            L.append('- tightest turning fit: corridor %s m against a %s m swept body plus '
                     '%s m of wall margin at %s 1/m, %s m to spare'
                     % (f(fit.get('width_m'), 2),
                        f(fit.get('need_m', 0.0) - 0.10, 2), f(0.10, 2),
                        f(fit.get('kappa'), 2), f(fit.get('room_min_m'), 2)))
        L.append('- body used for the fit: %s x %s m'
                 % tuple(f(v, 3) for v in (t.get('body_m') or [0, 0])))
        L.append('- narrow-and-curved rule: width <= %s m and |kappa| >= %s 1/m'
                 % (f(t.get('narrow_width_m'), 2), f(t.get('narrow_kappa'), 2)))
        if t.get('fail'):
            L.append('- **%s**' % t['fail'])
    else:
        L.append('- not measured')
    L.append('')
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
