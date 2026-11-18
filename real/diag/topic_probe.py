#!/usr/bin/env python3
import json
import math
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import diaglib

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)
LATCHED_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)

HINT_WORDS = ('joy', 'teleop', 'estop', 'e_stop', 'emergency', 'stop', 'brake', 'enable')


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_rot(q, v):
    w, x, y, z = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def quat_rpy(q):
    w, x, y, z = q
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return roll, pitch, math.atan2(siny, cosy)


class Probe(Node):
    def __init__(self, session, window):
        super().__init__('limo_topic_probe')
        self.session = session
        self.window = window
        self.stamps = {}
        self.latest = {}
        self.counts = {}
        self.tf_pairs = {}
        self.tf_static_pairs = {}
        self.tf_anomalies = {}
        self.static_tree = {}
        self.subs = []

    def subscribe(self, topic, type_name):
        try:
            msg_type = get_message(type_name)
        except (ImportError, ValueError, AttributeError) as exc:
            return 'type %s not importable (%s)' % (type_name, type(exc).__name__)
        qos = LATCHED_QOS if topic == '/tf_static' else SENSOR_QOS
        try:
            sub = self.create_subscription(
                msg_type, topic, lambda m, t=topic: self.on_msg(t, m), qos)
        except Exception as exc:
            return 'subscribe failed (%s: %s)' % (type(exc).__name__, exc)
        self.subs.append(sub)
        self.stamps[topic] = []
        self.counts[topic] = 0
        return None

    def on_msg(self, topic, msg):
        now = time.time()
        self.stamps.setdefault(topic, []).append(now)
        self.counts[topic] = self.counts.get(topic, 0) + 1
        self.latest[topic] = msg
        if topic == '/tf':
            self.on_tf(msg, now, self.tf_pairs, False)
        elif topic == '/tf_static':
            self.on_tf(msg, now, self.tf_static_pairs, True)

    def on_tf(self, msg, now, store, is_static):
        for tr in getattr(msg, 'transforms', []):
            parent = tr.header.frame_id.lstrip('/')
            child = tr.child_frame_id.lstrip('/')
            key = '%s->%s' % (parent, child)
            stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            rec = store.setdefault(key, {'count': 0, 'last_stamp': None, 'rate': None,
                                         'first_wall': now, 'last_wall': now})
            rec['count'] += 1
            rec['last_wall'] = now
            prev = rec['last_stamp']
            if prev is not None and not is_static:
                if stamp < prev - 1e-9:
                    a = self.tf_anomalies.setdefault(key, {'stamp_regression': 0, 'repeated_stamp': 0})
                    a['stamp_regression'] += 1
                elif abs(stamp - prev) < 1e-9:
                    a = self.tf_anomalies.setdefault(key, {'stamp_regression': 0, 'repeated_stamp': 0})
                    a['repeated_stamp'] += 1
            rec['last_stamp'] = stamp
            if is_static:
                t = tr.transform.translation
                r = tr.transform.rotation
                self.static_tree[child] = {
                    'parent': parent,
                    'xyz': (t.x, t.y, t.z),
                    'quat': (r.w, r.x, r.y, r.z),
                }

    def hz(self, topic):
        ts = self.stamps.get(topic) or []
        if len(ts) < 2:
            return None, None
        span = ts[-1] - ts[0]
        rate = (len(ts) - 1) / span if span > 0 else None
        gaps = [b - a for a, b in zip(ts, ts[1:])]
        jitter = statistics.pstdev(gaps) if len(gaps) > 1 else 0.0
        return rate, jitter

    def chain_to(self, target, root='base_link'):
        xyz = (0.0, 0.0, 0.0)
        quat = (1.0, 0.0, 0.0, 0.0)
        hops = []
        node = target
        for _ in range(32):
            if node == root:
                return {'ok': True, 'chain': list(reversed(hops)),
                        'xyz': xyz, 'rpy': quat_rpy(quat)}
            link = self.static_tree.get(node)
            if link is None:
                return {'ok': False, 'why': 'no static parent for frame "%s"' % node,
                        'chain': list(reversed(hops))}
            hops.append('%s->%s' % (link['parent'], node))
            xyz = tuple(a + b for a, b in zip(link['xyz'], quat_rot(link['quat'], xyz)))
            quat = quat_mul(link['quat'], quat)
            node = link['parent']
        return {'ok': False, 'why': 'static tree deeper than 32 hops', 'chain': hops}


def scan_report(msg):
    ranges = list(msg.ranges)
    n = len(ranges)
    bad_inf = sum(1 for r in ranges if math.isinf(r))
    bad_nan = sum(1 for r in ranges if math.isnan(r))
    zeros = sum(1 for r in ranges if r == 0.0)
    out = {
        'frame_id': msg.header.frame_id,
        'angle_min': msg.angle_min,
        'angle_max': msg.angle_max,
        'angle_increment': msg.angle_increment,
        'range_min': msg.range_min,
        'range_max': msg.range_max,
        'scan_time': msg.scan_time,
        'time_increment': msg.time_increment,
        'beams': n,
        'beams_expected': int(round((msg.angle_max - msg.angle_min) / msg.angle_increment)) + 1
        if msg.angle_increment else None,
        'inf_ratio': bad_inf / n if n else None,
        'nan_ratio': bad_nan / n if n else None,
        'zero_ratio': zeros / n if n else None,
    }
    blocked = []
    start = None
    for i, r in enumerate(ranges):
        bad = math.isinf(r) or math.isnan(r) or r <= msg.range_min or r == 0.0
        if bad and start is None:
            start = i
        elif not bad and start is not None:
            blocked.append((start, i - 1))
            start = None
    if start is not None:
        blocked.append((start, n - 1))
    out['blocked_runs'] = [
        {'i0': a, 'i1': b, 'beams': b - a + 1,
         'deg0': math.degrees(msg.angle_min + a * msg.angle_increment),
         'deg1': math.degrees(msg.angle_min + b * msg.angle_increment)}
        for a, b in blocked if b - a + 1 >= 3
    ]
    return out


def odom_report(msg):
    p = msg.pose.pose.position
    o = msg.pose.pose.orientation
    pc = list(msg.pose.covariance)
    tc = list(msg.twist.covariance)
    return {
        'frame_id': msg.header.frame_id,
        'child_frame_id': msg.child_frame_id,
        'position': [p.x, p.y, p.z],
        'yaw': diaglib.yaw_from_quat(o),
        'pose_cov_diag': [pc[0], pc[7], pc[14], pc[21], pc[28], pc[35]],
        'twist_cov_diag': [tc[0], tc[7], tc[14], tc[21], tc[28], tc[35]],
        'pose_cov_all_zero': all(abs(v) < 1e-12 for v in pc),
        'twist_cov_all_zero': all(abs(v) < 1e-12 for v in tc),
    }


def msg_to_dict(msg):
    out = {}
    for field in getattr(msg, 'get_fields_and_field_types', lambda: {})():
        try:
            val = getattr(msg, field)
        except AttributeError:
            continue
        if isinstance(val, (int, float, bool, str)):
            out[field] = val
        elif hasattr(val, 'get_fields_and_field_types'):
            out[field] = msg_to_dict(val)
        else:
            try:
                out[field] = list(val)[:16]
            except TypeError:
                out[field] = repr(val)
    return out


def main():
    ap = diaglib.base_parser('probe every topic the race stack depends on')
    ap.add_argument('--window', type=float, default=10.0,
                    help='seconds of traffic to average the rates over (default 10)')
    ap.add_argument('--discover', type=float, default=5.0,
                    help='seconds to let discovery settle before subscribing (default 5)')
    args = ap.parse_args()
    session = diaglib.Session(args, 'topic_probe')

    want = session.cfg.get('topics', {})
    required = ['/scan', '/odom', '/tf', '/tf_static', '/imu']
    optional = list(diaglib.filtered_odom_names(want)) \
        + [want.get('limo_status', '/limo_status'), want.get('cmd_vel', '/cmd_vel'),
           want.get('ack_cmd', '/limo/ack_cmd')]

    rclpy.init()
    node = Probe(session, args.window)
    report = {
        'model': session.model, 'hostname': session.host, 'config': session.cfg_path,
        'device_tree': session.model_raw, 'sim': session.sim,
        'date': time.strftime('%Y-%m-%dT%H:%M:%S'), 'window_s': args.window,
    }
    try:
        t_end = time.time() + args.discover
        while time.time() < t_end and not session.expired():
            rclpy.spin_once(node, timeout_sec=0.2)

        names = dict(node.get_topic_names_and_types())
        report['topics_seen'] = sorted(names)
        print('discovered %d topics' % len(names))

        endpoints = {}
        for topic in sorted(names):
            try:
                pubs = [i.node_name for i in node.get_publishers_info_by_topic(topic)]
                subs = [i.node_name for i in node.get_subscriptions_info_by_topic(topic)]
            except Exception:
                pubs, subs = [], []
            endpoints[topic] = {
                'types': names[topic],
                'publishers': sorted(set(pubs)),
                'subscribers': sorted(set(subs)),
            }

        sub_errors = {}
        for topic, info in endpoints.items():
            err = node.subscribe(topic, info['types'][0])
            if err:
                sub_errors[topic] = err

        print('averaging rates over %.0fs' % args.window)
        t_end = time.time() + args.window
        while time.time() < t_end:
            if session.check_deadline('the rate window'):
                break
            rclpy.spin_once(node, timeout_sec=0.1)

        for topic, info in endpoints.items():
            rate, jitter = node.hz(topic)
            info['count'] = node.counts.get(topic, 0)
            info['hz'] = rate
            info['period_ms'] = (1000.0 / rate) if rate else None
            info['period_jitter_ms'] = (jitter * 1000.0) if jitter is not None else None
            if topic in sub_errors:
                info['subscribe_error'] = sub_errors[topic]
        report['endpoints'] = endpoints

        for topic in required + optional:
            if topic not in names:
                session.note_missing(topic, 'not advertised by any node')
            elif node.counts.get(topic, 0) == 0:
                session.note_missing(topic, 'advertised but no message in %.0fs' % args.window)

        scan_topic = want.get('scan', '/scan')
        if node.latest.get(scan_topic) is not None:
            report['scan'] = scan_report(node.latest[scan_topic])

        filtered = diaglib.filtered_odom_names(want)
        seen = [t for t in filtered if node.latest.get(t) is not None]
        for key, topic in (('odom', want.get('odom', '/odom')),
                           ('odom_filtered', seen[0] if seen else filtered[0])):
            if node.latest.get(topic) is not None:
                report[key] = odom_report(node.latest[topic])
                report[key]['topic'] = topic
            else:
                report[key] = {'topic': topic, 'status': 'missing',
                               'tried': list(filtered) if key == 'odom_filtered' else None}

        imu_topic = want.get('imu', '/imu')
        imu_note = ''
        if node.latest.get(imu_topic) is None:
            alt = diaglib.find_topic_of_type(node, 'sensor_msgs/msg/Imu', (imu_topic,))
            if alt and alt != imu_topic and node.latest.get(alt) is not None:
                imu_note = ('%s is not published here, measuring %s instead'
                            % (imu_topic, alt))
                print('  %s' % imu_note)
                imu_topic = alt
        imu = node.latest.get(imu_topic)
        if imu is not None:
            gz = []
            t_end = time.time() + min(5.0, max(1.0, session.remaining() - 5.0))
            node.stamps[imu_topic] = []
            marker = {'n': 0}

            def grab(m):
                gz.append(m.angular_velocity.z)
                marker['n'] += 1
            extra = node.create_subscription(type(imu), imu_topic, grab, SENSOR_QOS)
            while time.time() < t_end:
                rclpy.spin_once(node, timeout_sec=0.05)
            node.destroy_subscription(extra)
            report['imu'] = {
                'topic': imu_topic,
                'frame_id': imu.header.frame_id,
                'samples': len(gz),
                'gyro_z_bias': diaglib.mean(gz),
                'gyro_z_stdev': statistics.pstdev(gz) if len(gz) > 1 else None,
                'note': 'valid only if the robot stood still during the probe',
                'substituted': imu_note or None,
            }
        else:
            report['imu'] = {'topic': imu_topic, 'status': 'missing'}

        tf_pubs = endpoints.get('/tf', {}).get('publishers', [])
        pairs = {}
        for key, rec in node.tf_pairs.items():
            span = rec['last_wall'] - rec['first_wall']
            pairs[key] = {
                'count': rec['count'],
                'hz': (rec['count'] - 1) / span if span > 0 and rec['count'] > 1 else None,
                'anomalies': node.tf_anomalies.get(key, {}),
            }
        odom_child = (report.get('odom') or {}).get('child_frame_id') or 'base_link'
        odom_frame = (report.get('odom') or {}).get('frame_id') or 'odom'
        odom_key = '%s->%s' % (odom_frame, odom_child)
        warnings = []
        if odom_key not in pairs:
            warnings.append('%s was never seen on /tf - nothing publishes the odometry TF'
                            % odom_key)
        if len(tf_pubs) > 1:
            warnings.append('%d nodes publish on /tf (%s) - check that only one of them '
                            'publishes %s' % (len(tf_pubs), ', '.join(tf_pubs), odom_key))
        anom = pairs.get(odom_key, {}).get('anomalies', {})
        if anom.get('stamp_regression') or anom.get('repeated_stamp'):
            warnings.append('%s shows %d stamp regressions and %d repeated stamps, which is '
                            'what two nodes publishing the same TF looks like'
                            % (odom_key, anom.get('stamp_regression', 0),
                               anom.get('repeated_stamp', 0)))
        if odom_key in node.tf_static_pairs:
            warnings.append('%s is also on /tf_static, which conflicts with the dynamic TF'
                            % odom_key)
        report['tf'] = {
            'tf_publishers': tf_pubs,
            'tf_static_publishers': endpoints.get('/tf_static', {}).get('publishers', []),
            'dynamic_pairs': pairs,
            'static_pairs': sorted(node.tf_static_pairs),
            'odom_tf_key': odom_key,
            'warnings': warnings,
            'static_tree': {k: {'parent': v['parent'], 'xyz': list(v['xyz'])}
                            for k, v in node.static_tree.items()},
        }
        for w in warnings:
            print('  TF warning: %s' % w)

        lidar_frame = (report.get('scan') or {}).get('frame_id')
        if lidar_frame:
            report['base_link_to_lidar'] = dict(
                node.chain_to(lidar_frame.lstrip('/')), frame=lidar_frame)
        else:
            report['base_link_to_lidar'] = {'ok': False, 'why': '/scan frame_id unknown'}

        status_topic = want.get('limo_status', '/limo_status')
        status = node.latest.get(status_topic)
        if status is not None:
            fields = msg_to_dict(status)
            mode = fields.get('motion_mode')
            want_mode = session.cfg.get('limo_status', {}).get('ackermann_motion_mode', 1)
            report['limo_status'] = {
                'topic': status_topic,
                'type': endpoints.get(status_topic, {}).get('types', [None])[0],
                'fields': fields,
                'motion_mode': mode,
                'ackermann_motion_mode_expected': want_mode,
                'is_ackermann': (mode == want_mode) if mode is not None else None,
                'battery_voltage': fields.get('battery_voltage'),
                'error_code': fields.get('error_code'),
            }
            if mode is not None and mode != want_mode:
                print('  WARNING: motion_mode=%s, not the expected Ackermann value %s'
                      % (mode, want_mode))
        else:
            report['limo_status'] = {'topic': status_topic, 'status': 'missing'}

        cmd_topic = want.get('cmd_vel', '/cmd_vel')
        report['cmd_vel'] = {
            'topic': cmd_topic,
            'publishers': endpoints.get(cmd_topic, {}).get('publishers', []),
            'subscribers': endpoints.get(cmd_topic, {}).get('subscribers', []),
        }
        if not report['cmd_vel']['subscribers']:
            session.note_missing(cmd_topic + ' subscriber',
                                 'no node consumes it - bringup may not be running')

        hints = {'topics': [], 'services': []}
        for topic in sorted(names):
            low = topic.lower()
            if any(w in low for w in HINT_WORDS):
                hints['topics'].append({'topic': topic, 'types': names[topic],
                                        'publishers': endpoints[topic]['publishers']})
        try:
            for svc, types in node.get_service_names_and_types():
                low = svc.lower()
                if any(w in low for w in HINT_WORDS):
                    hints['services'].append({'service': svc, 'types': types})
        except Exception as exc:
            hints['services_error'] = '%s: %s' % (type(exc).__name__, exc)
        report['safety_interfaces'] = hints

        report['nodes'] = sorted('%s%s' % (ns if ns != '/' else '/', n)
                                 for n, ns in node.get_node_names_and_namespaces())
        report['missing'] = session.missing
        report['elapsed_s'] = session.elapsed()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    with open(session.path('probe.json'), 'w') as fh:
        json.dump(report, fh, indent=2, default=str)
    write_md(session, report)
    print('wrote %s and %s' % (session.path('probe.json'), session.path('probe.md')))
    return 0


def write_md(session, r):
    f = diaglib.fmt
    L = []
    L.append('# topic_probe - %s @ %s' % (r['model'], r['hostname']))
    L.append('')
    L.append('- date: %s' % r['date'])
    L.append('- config: `%s`' % r['config'])
    L.append('- device-tree: `%s`' % r['device_tree'])
    L.append('- sim mode: %s, rate window: %.0f s, elapsed: %s s'
             % (r['sim'], r['window_s'], f(r.get('elapsed_s'), 1)))
    L.append('')

    miss = r.get('missing') or []
    L.append('## missing')
    L.append('')
    if miss:
        for m in miss:
            L.append('- **missing** `%s` - %s' % (m['name'], m['why']))
    else:
        L.append('- none')
    L.append('')

    L.append('## topics')
    L.append('')
    L.append('| topic | type | Hz | period ms | jitter ms | publishers | subscribers |')
    L.append('|---|---|---|---|---|---|---|')
    for topic in sorted(r.get('endpoints', {})):
        e = r['endpoints'][topic]
        L.append('| `%s` | %s | %s | %s | %s | %s | %s |' % (
            topic, ', '.join(e['types']), f(e.get('hz'), 2), f(e.get('period_ms'), 1),
            f(e.get('period_jitter_ms'), 2),
            ', '.join(e['publishers']) or '-', ', '.join(e['subscribers']) or '-'))
    L.append('')

    s = r.get('scan')
    L.append('## /scan')
    L.append('')
    if not s:
        L.append('- **missing**')
    else:
        L.append('- frame_id: `%s`' % s['frame_id'])
        L.append('- angle: min %s rad (%s deg), max %s rad (%s deg), increment %s rad (%s deg)'
                 % (f(s['angle_min'], 4), f(math.degrees(s['angle_min']), 1),
                    f(s['angle_max'], 4), f(math.degrees(s['angle_max']), 1),
                    f(s['angle_increment'], 6), f(math.degrees(s['angle_increment']), 3)))
        L.append('- range: %s .. %s m' % (f(s['range_min']), f(s['range_max'])))
        L.append('- beams: %s (angle span implies %s)' % (s['beams'], s['beams_expected']))
        L.append('- inf %s, NaN %s, zero %s of the beams'
                 % (f(s['inf_ratio'], 4), f(s['nan_ratio'], 4), f(s['zero_ratio'], 4)))
        L.append('- scan_time %s s, time_increment %s s'
                 % (f(s['scan_time'], 5), f(s['time_increment'], 6)))
        if s['blocked_runs']:
            L.append('- beam runs blocked by the chassis (>= 3 beams):')
            for b in s['blocked_runs']:
                L.append('  - index %d..%d (%d beams), %s deg .. %s deg'
                         % (b['i0'], b['i1'], b['beams'], f(b['deg0'], 1), f(b['deg1'], 1)))
        else:
            L.append('- no blocked beam run of 3 beams or more')
    L.append('')

    for key, title in (('odom', '/odom'), ('odom_filtered', 'filtered odometry')):
        o = r.get(key) or {}
        L.append('## %s' % (o.get('topic') or title))
        L.append('')
        if o.get('status') == 'missing':
            L.append('- **missing**')
        else:
            L.append('- frame_id `%s` -> child_frame_id `%s`'
                     % (o.get('frame_id'), o.get('child_frame_id')))
            L.append('- pose [x y z] = %s, yaw %s rad'
                     % ([round(v, 4) for v in o.get('position', [])], f(o.get('yaw'), 4)))
            L.append('- pose covariance diag: %s%s'
                     % ([round(v, 6) for v in o.get('pose_cov_diag', [])],
                        ' (all zero)' if o.get('pose_cov_all_zero') else ''))
            L.append('- twist covariance diag: %s%s'
                     % ([round(v, 6) for v in o.get('twist_cov_diag', [])],
                        ' (all zero)' if o.get('twist_cov_all_zero') else ''))
        L.append('')

    i = r.get('imu') or {}
    L.append('## /imu')
    L.append('')
    if i.get('status') == 'missing':
        L.append('- **missing**')
    else:
        L.append('- frame_id `%s`, %s samples' % (i.get('frame_id'), i.get('samples')))
        L.append('- gyro z bias %s rad/s (stdev %s) - %s'
                 % (f(i.get('gyro_z_bias'), 5), f(i.get('gyro_z_stdev'), 5), i.get('note')))
        if i.get('substituted'):
            L.append('- **note**: %s' % i['substituted'])
    L.append('')

    t = r.get('tf') or {}
    L.append('## TF')
    L.append('')
    L.append('- /tf publishers: %s' % (', '.join(t.get('tf_publishers', [])) or 'none'))
    L.append('- /tf_static publishers: %s'
             % (', '.join(t.get('tf_static_publishers', [])) or 'none'))
    L.append('- odometry TF key: `%s`' % t.get('odom_tf_key'))
    L.append('')
    L.append('| transform | kind | count | Hz | stamp regressions | repeated stamps |')
    L.append('|---|---|---|---|---|---|')
    for key in sorted(t.get('dynamic_pairs', {})):
        p = t['dynamic_pairs'][key]
        a = p.get('anomalies', {})
        L.append('| `%s` | dynamic | %d | %s | %d | %d |'
                 % (key, p['count'], f(p.get('hz'), 2),
                    a.get('stamp_regression', 0), a.get('repeated_stamp', 0)))
    for key in sorted(t.get('static_pairs', [])):
        L.append('| `%s` | static | - | - | - | - |' % key)
    L.append('')
    if t.get('warnings'):
        for w in t['warnings']:
            L.append('- **warning**: %s' % w)
    else:
        L.append('- no duplicate-publisher warning')
    L.append('')

    b = r.get('base_link_to_lidar') or {}
    L.append('## base_link -> lidar')
    L.append('')
    if b.get('ok'):
        L.append('- frame `%s` via %s' % (b.get('frame'), ' , '.join(b.get('chain', []))))
        L.append('- translation [x y z] = [%s, %s, %s] m'
                 % tuple(f(v, 4) for v in b['xyz']))
        L.append('- rotation [roll pitch yaw] = [%s, %s, %s] rad'
                 % tuple(f(v, 4) for v in b['rpy']))
    else:
        L.append('- **missing**: %s' % b.get('why'))
    L.append('')

    s = r.get('limo_status') or {}
    L.append('## /limo_status')
    L.append('')
    if s.get('status') == 'missing':
        L.append('- **missing** (expected in Gazebo, a real problem on the robot)')
    else:
        L.append('- type `%s`' % s.get('type'))
        L.append('- motion_mode %s, expected Ackermann value %s -> **%s**'
                 % (s.get('motion_mode'), s.get('ackermann_motion_mode_expected'),
                    {True: 'Ackermann', False: 'NOT Ackermann', None: 'unknown'}[s.get('is_ackermann')]))
        L.append('- battery_voltage %s, error_code %s'
                 % (f(s.get('battery_voltage'), 2), s.get('error_code')))
        L.append('- all fields: `%s`' % json.dumps(s.get('fields', {}), default=str))
    L.append('')

    c = r.get('cmd_vel') or {}
    L.append('## /cmd_vel and safety interfaces')
    L.append('')
    L.append('- `%s` publishers: %s' % (c.get('topic'), ', '.join(c.get('publishers', [])) or 'none'))
    L.append('- `%s` subscribers: %s' % (c.get('topic'), ', '.join(c.get('subscribers', [])) or 'none'))
    h = r.get('safety_interfaces', {})
    if h.get('topics'):
        L.append('- joystick / stop related topics:')
        for x in h['topics']:
            L.append('  - `%s` (%s) from %s'
                     % (x['topic'], ', '.join(x['types']), ', '.join(x['publishers']) or 'none'))
    else:
        L.append('- no joystick or stop related topic found')
    if h.get('services'):
        L.append('- joystick / stop related services:')
        for x in h['services']:
            L.append('  - `%s` (%s)' % (x['service'], ', '.join(x['types'])))
    else:
        L.append('- no joystick or stop related service found')
    L.append('')

    L.append('## nodes')
    L.append('')
    for n in r.get('nodes', []):
        L.append('- `%s`' % n)
    L.append('')

    with open(session.path('probe.md'), 'w') as fh:
        fh.write('\n'.join(L))


if __name__ == '__main__':
    sys.exit(main())
