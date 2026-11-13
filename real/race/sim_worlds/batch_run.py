#!/usr/bin/env python3
import argparse
import csv
import json
import math
import os
import subprocess
import sys
import time
import signal

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REPO = os.environ.get('WORKSPACE_ROOT', os.path.dirname(os.path.dirname(RACE)))
sys.path.insert(0, RACE)

COLS = ['world', 'laps', 'pass_run', 'coverage_ok', 'contact', 'obs_min_dist_m', 'plan_gap_max_m',
        'ghost_per_lap', 'ghost_avoid_events', 'max_stop_s', 'lap_times_s',
        'lat_err_max_m', 'loc_err_mean_m', 'exit_reason']


def run_one(world, tag, args, logdir):
    env = dict(os.environ)
    if world:
        env['WORLD'] = world
    env['LOCK_WAIT'] = '1800'
    cmd = [args.harness, tag, '--mode', args.mode, '--laps', str(args.laps),
           '--stall-timeout', str(args.stall_timeout), '--duration', str(args.duration)]
    if args.path_npz:
        cmd += ['--path-npz', os.path.abspath(args.path_npz)]
    cmd += list(args.extra or [])
    t0 = time.time()
    p = subprocess.Popen(['bash'] + cmd, cwd=REPO, env=env,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, start_new_session=True)
    try:
        stdout, _ = p.communicate(timeout=args.per_run_timeout)
    except (subprocess.TimeoutExpired, KeyboardInterrupt):
        os.killpg(p.pid, signal.SIGTERM)
        try:
            p.communicate(timeout=45)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.communicate()
        raise
    return p.returncode, time.time() - t0, stdout or ''


def read_result(tag, world, args):
    d = os.path.join(REPO, 'logs', 'tmp', tag)
    jf = os.path.join(d, 'race_node_real.json')
    out = {'world': os.path.basename(world) if world else 'clean',
           'laps': 0, 'contact': 'n/a', 'obs_min_dist_m': None,
           'ghost_per_lap': None, 'ghost_avoid_events': None, 'max_stop_s': None,
           'lap_times_s': '', 'lat_err_max_m': None, 'loc_err_mean_m': None,
           'exit_reason': 'no result', 'pass_run': False, 'coverage_ok': False}
    if not os.path.isfile(jf):
        return out, d
    with open(jf) as fh:
        j = json.load(fh)
    out['laps'] = j.get('lap_count', 0)
    out['plan_gap_max_m'] = None
    out['exit_reason'] = j.get('exit_reason')
    out['max_stop_s'] = j.get('max_stop_s')
    out['ghost_avoid_events'] = j.get('ghost_avoid_events')
    out['lat_err_max_m'] = j.get('lat_err_max_m')
    out['loc_err_mean_m'] = j.get('loc_err_mean_m')
    out['lap_times_s'] = ' / '.join('%.2f' % l['time_s'] for l in (j.get('laps') or []))
    tracks = j.get('tracks_seen') or 0
    laps = max(j.get('lap_count', 0), 1)
    out['ghost_per_lap'] = None
    if world:
        chk = os.path.join(d, 'obstacle_check.json')
        cmd = [sys.executable, os.path.join(RACE, 'tools', 'sim_obstacle_check.py'),
               '--csv', os.path.join(d, 'race_raw.csv'), '--world', world,
               '--map-name', args.map_name, '--out', chk,
               '--body-length', str(args.body_length), '--body-width', str(args.body_width)]
        try:
            subprocess.run(cmd, cwd=REPO, capture_output=True, text=True, timeout=300)
        except subprocess.TimeoutExpired:
            pass
        if os.path.isfile(chk):
            with open(chk) as fh:
                c = json.load(fh)
            out['contact'] = 'YES' if c.get('any_contact') else 'no'
            w = c.get('worst') or {}
            out['obs_min_dist_m'] = w.get('distance_m')
            out['plan_gap_max_m'] = c.get('plan_vs_measured_gap_max_m')
            n_obs = len([o for o in c.get('obstacles', [])
                         if o.get('min_distance_m') is not None])
            out['ghost_per_lap'] = round(max(tracks - n_obs, 0) / laps, 3)
    else:
        out['contact'] = 'no obstacles'
        out['ghost_per_lap'] = round(tracks / laps, 3)
    # World-file checks above are useful localization diagnostics. Only actual
    # ModelStates coverage/contact/standstill determines the final verdict.
    gf = os.path.join(d, 'groundtruth_summary.json')
    if os.path.isfile(gf):
        with open(gf) as fh:
            g = json.load(fh)
        out['pass_run'] = bool(g.get('pass_run'))
        out['coverage_ok'] = bool(g.get('coverage_ok'))
        out['max_stop_s'] = g.get('max_standstill_s')
        distances = g.get('min_distance_by_obstacle') or {}
        out['obs_min_dist_m'] = min(distances.values()) if distances else None
        out['contact'] = ('YES' if g.get('any_contact_measured') else
                          'no' if g.get('contact_free_certified') else 'unknown')
    else:
        out['contact'] = 'unknown'
    return out, d


def main():
    ap = argparse.ArgumentParser(description='run a list of worlds and tabulate the results')
    ap.add_argument('--worlds', nargs='*', default=None,
                    help='world files; default is every generated random world')
    ap.add_argument('--index', default=os.path.join(HERE, 'generated', 'index.json'))
    ap.add_argument('--clean-first', action='store_true',
                    help='also run the obstacle-free track as the Q1 baseline')
    ap.add_argument('--mode', default='q2')
    ap.add_argument('--laps', type=int, default=3)
    ap.add_argument('--stall-timeout', type=float, default=60.0)
    ap.add_argument('--duration', type=float, default=360.0)
    ap.add_argument('--path-npz')
    ap.add_argument('--map-name', default='sim_track')
    ap.add_argument('--tag-prefix', default='batch')
    ap.add_argument('--harness', default='real/race/tools/run_sim.sh')
    ap.add_argument('--per-run-timeout', type=float, default=900.0)
    ap.add_argument('--total-timeout', type=float, default=10800.0)
    ap.add_argument('--body-length', type=float, default=0.37)
    ap.add_argument('--body-width', type=float, default=0.31)
    ap.add_argument('--out', default=None)
    ap.add_argument('--limit', type=int, default=0)
    ap.add_argument('--extra', nargs='*', default=None,
                    help='extra race_node_real.py arguments, e.g. --config path')
    args = ap.parse_args()

    worlds = list(args.worlds or [])
    if not worlds and os.path.isfile(args.index):
        with open(args.index) as fh:
            idx = json.load(fh)
        worlds = [w['world'] for w in idx['worlds']]
    if args.limit:
        worlds = worlds[:args.limit]
    jobs = ([None] if args.clean_first else []) + worlds
    if not jobs:
        print('nothing to run')
        return 2
    stamp = time.strftime('%Y%m%d_%H%M%S')
    out_path = args.out or os.path.join(REPO, 'logs', 'tmp',
                                        '%s_%s.csv' % (args.tag_prefix, stamp))
    rows = []
    t_start = time.time()
    print('running %d jobs, mode %s, %d laps each' % (len(jobs), args.mode, args.laps))
    for k, w in enumerate(jobs):
        if time.time() - t_start > args.total_timeout:
            print('total timeout reached, stopping after %d jobs' % k)
            break
        tag = '%s_%02d' % (args.tag_prefix, k)
        label = os.path.basename(w) if w else 'clean'
        print('')
        print('[%d/%d] %s -> logs/tmp/%s' % (k + 1, len(jobs), label, tag))
        try:
            rc, dt, output = run_one(w, tag, args, None)
            os.makedirs(os.path.join(REPO,'logs','tmp',tag),exist_ok=True)
            with open(os.path.join(REPO,'logs','tmp',tag,'harness.log'),'w') as fh:
                fh.write(output)
        except subprocess.TimeoutExpired:
            rc, dt = -1, args.per_run_timeout
            print('  per-run timeout')
        row, d = read_result(tag, w, args)
        row['_dir'] = d
        rows.append(row)
        print('  laps %s, contact %s, min obstacle distance %s, ghosts/lap %s, '
              'max stop %s s, %.0f s wall'
              % (row['laps'], row['contact'],
                 'n/a' if row['obs_min_dist_m'] is None else '%.4f' % row['obs_min_dist_m'],
                 row['ghost_per_lap'],
                 'n/a' if row['max_stop_s'] is None else '%.2f' % row['max_stop_s'], dt))
        with open(out_path, 'w', newline='') as fh:
            wr = csv.DictWriter(fh, fieldnames=COLS, extrasaction='ignore')
            wr.writeheader()
            for rr in rows:
                wr.writerow(rr)
    print('')
    print('| world | laps | contact | obstacle min m | ghosts/lap | max stop s | lap times s |')
    print('|---|---|---|---|---|---|---|')
    for r in rows:
        print('| %s | %s | %s | %s | %s | %s | %s |'
              % (r['world'], r['laps'], r['contact'],
                 'n/a' if r['obs_min_dist_m'] is None else '%.4f' % r['obs_min_dist_m'],
                 r['ghost_per_lap'],
                 'n/a' if r['max_stop_s'] is None else '%.2f' % r['max_stop_s'],
                 r['lap_times_s']))
    ok = [r for r in rows if r['pass_run']]
    print('')
    print('%d of %d runs: %d laps, no contact, longest standstill under 4.5 s'
          % (len(ok), len(rows), args.laps))
    print('table: %s' % out_path)
    return 0 if len(rows)==len(jobs) and len(ok)==len(jobs) else 1


if __name__ == '__main__':
    sys.exit(main())
