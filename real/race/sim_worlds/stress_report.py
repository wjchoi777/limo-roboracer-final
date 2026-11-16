#!/usr/bin/env python3
"""Tabulate stress runs: completion, contact, standstill, lap times and the
true localization error (AMCL pose in race_raw.csv against the Gazebo
ModelStates pose in groundtruth.csv).

race_node_real.json's own loc_err columns compare against /odom, which the
injector corrupts on purpose, so they cannot be used under odometry faults.
"""
import argparse
import bisect
import csv
import json
import math
import os
import sys


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def loc_error(rundir):
    gt_path = os.path.join(rundir, 'groundtruth.csv')
    raw_path = os.path.join(rundir, 'race_raw.csv')
    if not (os.path.isfile(gt_path) and os.path.isfile(raw_path)):
        return {}
    ts, xs, ys, yaws, walls = [], [], [], [], []
    with open(gt_path) as fh:
        for row in csv.DictReader(fh):
            try:
                ts.append(float(row['sim_t']))
                walls.append(float(row['wall_t']))
                xs.append(float(row['car_x']))
                ys.append(float(row['car_y']))
                yaws.append(float(row['car_yaw']))
            except (KeyError, TypeError, ValueError):
                continue
    if len(ts) < 10:
        return {}
    # race_raw.csv's t counts sim seconds from node start; groundtruth.csv keeps
    # absolute sim time. The wall clock column gives the offset between them.
    jf = os.path.join(rundir, 'race_node_real.json')
    if not os.path.isfile(jf):
        return {}
    with open(jf) as fh:
        start_wall = json.load(fh).get('started_wall_time')
    if not start_wall:
        return {}
    i = min(max(bisect.bisect_left(walls, start_wall), 1), len(walls) - 1)
    w0, w1 = walls[i - 1], walls[i]
    f = 0.0 if w1 <= w0 else (start_wall - w0) / (w1 - w0)
    t_offset = ts[i - 1] + f * (ts[i] - ts[i - 1])
    # The map frame sits a constant offset from the Gazebo world frame (the map
    # origin is the start line). Take it from the first seconds, where AMCL is
    # still on its seed, and report the residual against it.
    paired = []
    with open(raw_path) as fh:
        for row in csv.DictReader(fh):
            try:
                t_rel = float(row['t'])
                mx, my, myaw = float(row['map_x']), float(row['map_y']), float(row['map_yaw'])
            except (KeyError, TypeError, ValueError):
                continue
            t = t_rel + t_offset
            if t < ts[0] or t > ts[-1]:
                continue
            i = bisect.bisect_left(ts, t)
            i = min(max(i, 1), len(ts) - 1)
            t0, t1 = ts[i - 1], ts[i]
            f = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
            gx = xs[i - 1] + f * (xs[i] - xs[i - 1])
            gy = ys[i - 1] + f * (ys[i] - ys[i - 1])
            gyaw = yaws[i - 1] + f * wrap(yaws[i] - yaws[i - 1])
            paired.append((t_rel, mx - gx, my - gy, wrap(myaw - gyaw)))
    if len(paired) < 10:
        return {}
    head = [p for p in paired if p[0] <= 5.0] or paired[:20]
    ox = sorted(p[1] for p in head)[len(head) // 2]
    oy = sorted(p[2] for p in head)[len(head) // 2]
    oyaw = sorted(p[3] for p in head)[len(head) // 2]
    errs = [math.hypot(p[1] - ox, p[2] - oy) for p in paired]
    yerrs = [abs(wrap(p[3] - oyaw)) for p in paired]
    errs_sorted = sorted(errs)
    return {'map_offset_m': '%.3f,%.3f' % (ox, oy),
            'loc_err_mean_m': sum(errs) / len(errs),
            'loc_err_p95_m': errs_sorted[int(0.95 * (len(errs) - 1))],
            'loc_err_max_m': errs_sorted[-1],
            'loc_yaw_err_max_deg': math.degrees(max(yerrs)),
            'loc_samples': len(errs)}


def row_for(rundir, label=''):
    out = {'run': label or os.path.basename(rundir)}
    jf = os.path.join(rundir, 'race_node_real.json')
    gf = os.path.join(rundir, 'groundtruth_summary.json')
    if os.path.isfile(jf):
        with open(jf) as fh:
            j = json.load(fh)
        out['laps_node'] = j.get('lap_count')
        out['exit'] = j.get('exit_reason')
        out['lap_times'] = ' / '.join('%.2f' % l['time_s'] for l in (j.get('laps') or []))
        for k in ('plan_ms_max', 'plan_age_max', 'lat_err_max_m', 'reseed_events',
                  'creep_events', 'rejoin_giveups', 'scan_hz'):
            out[k] = j.get(k)
    if os.path.isfile(gf):
        with open(gf) as fh:
            g = json.load(fh)
        out['pass_run'] = g.get('pass_run')
        out['laps_gt'] = (g.get('groundtruth_laps') or {}).get('progress_laps')
        out['contact'] = ('YES' if g.get('any_contact_measured') or
                          g.get('physics_obstacle_contact') else
                          'no' if g.get('contact_free_certified') else '?')
        out['max_stop_s'] = g.get('max_standstill_s')
        d = g.get('min_distance_by_obstacle') or {}
        out['obs_min_m'] = min(d.values()) if d else None
    out.update(loc_error(rundir))
    cfg = os.path.join(rundir, 'fault_config.json')
    if os.path.isfile(cfg):
        with open(cfg) as fh:
            out['fault'] = json.load(fh).get('_name', '')
    return out


COLS = ['run', 'fault', 'pass_run', 'laps_node', 'laps_gt', 'contact', 'obs_min_m',
        'max_stop_s', 'lap_times', 'loc_err_mean_m', 'loc_err_p95_m', 'loc_err_max_m',
        'loc_yaw_err_max_deg', 'map_offset_m', 'lat_err_max_m', 'plan_ms_max', 'plan_age_max',
        'reseed_events', 'creep_events', 'rejoin_giveups', 'scan_hz', 'exit']


def fmt(v):
    if v is None:
        return ''
    if isinstance(v, float):
        return '%.3f' % v
    return str(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dirs', nargs='+')
    ap.add_argument('--csv', default='')
    ap.add_argument('--markdown', action='store_true')
    args = ap.parse_args()
    rows = [row_for(d) for d in args.dirs if os.path.isdir(d)]
    if args.csv:
        with open(args.csv, 'w', newline='') as fh:
            wr = csv.DictWriter(fh, fieldnames=COLS, extrasaction='ignore')
            wr.writeheader()
            for r in rows:
                wr.writerow({k: fmt(r.get(k)) for k in COLS})
        print('wrote %s' % args.csv)
    show = ['run', 'fault', 'pass_run', 'laps_gt', 'contact', 'max_stop_s', 'lap_times',
            'loc_err_mean_m', 'loc_err_p95_m', 'loc_yaw_err_max_deg', 'plan_age_max', 'exit']
    if args.markdown:
        print('| ' + ' | '.join(show) + ' |')
        print('|' + '---|' * len(show))
    for r in rows:
        print('| ' + ' | '.join(fmt(r.get(k)) for k in show) + ' |')
    return 0


if __name__ == '__main__':
    sys.exit(main())
