#!/usr/bin/env python3
import argparse
import csv
import glob
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(RACE))


def main():
    ap = argparse.ArgumentParser(description='rebuild the batch result table from run logs')
    ap.add_argument('--prefix', default='rb')
    ap.add_argument('--index', default=os.path.join(HERE, 'generated', 'index.json'))
    ap.add_argument('--map-name', default='sim_track')
    ap.add_argument('--laps', type=int, default=3)
    ap.add_argument('--body-length', type=float, default=0.19)
    ap.add_argument('--body-width', type=float, default=0.31)
    ap.add_argument('--recheck', action='store_true', help='re-run sim_obstacle_check')
    ap.add_argument('--out', default=None)
    args = ap.parse_args()

    worlds = []
    if os.path.isfile(args.index):
        with open(args.index) as fh:
            worlds = [w['world'] for w in json.load(fh)['worlds']]
    dirs = sorted(glob.glob(os.path.join(REPO, 'logs', 'tmp', args.prefix + '_*')))
    rows = []
    for d in dirs:
        if not os.path.isdir(d):
            continue
        tail = os.path.basename(d).rsplit('_', 1)[1]
        if not tail.isdigit():
            continue
        k = int(tail)
        world = worlds[k] if k < len(worlds) else None
        jf = os.path.join(d, 'race_node_real.json')
        if not os.path.isfile(jf):
            continue
        with open(jf) as fh:
            j = json.load(fh)
        chk = os.path.join(d, 'obstacle_check.json')
        if world and (args.recheck or not os.path.isfile(chk)):
            subprocess.run([sys.executable, os.path.join(RACE, 'tools', 'sim_obstacle_check.py'),
                            '--csv', os.path.join(d, 'race_raw.csv'), '--world', world,
                            '--map-name', args.map_name, '--out', chk,
                            '--body-length', str(args.body_length),
                            '--body-width', str(args.body_width)],
                           cwd=REPO, capture_output=True, text=True, timeout=300)
        contact, mind, n_obs, gap = 'n/a', None, 0, None
        if os.path.isfile(chk):
            with open(chk) as fh:
                c = json.load(fh)
            contact = 'YES' if c.get('any_contact') else 'no'
            mind = (c.get('worst') or {}).get('distance_m')
            gap = c.get('plan_vs_measured_gap_max_m')
            n_obs = len(c.get('obstacles', []))
        laps = j.get('lap_count', 0)
        rows.append({
            'world': os.path.basename(world) if world else 'clean',
            'obstacles': n_obs,
            'laps': laps,
            'contact': contact,
            'obs_min_m': mind,
            'plan_gap_max_m': gap,
            'ghost_avoid': j.get('ghost_avoid_events'),
            'tracks_created': j.get('tracks_seen'),
            'max_stop_s': j.get('max_stop_s'),
            'stuck_attempts': j.get('stuck_attempts'),
            'lap_times_s': ' / '.join('%.1f' % l['time_s'] for l in (j.get('laps') or [])),
            'lat_err_max_m': j.get('lat_err_max_m'),
            'exit_reason': j.get('exit_reason'),
            'pass': (laps >= args.laps and contact == 'no'
                     and (j.get('max_stop_s') or 0) < 4.5),
        })
    if not rows:
        print('no results under logs/tmp/%s_*' % args.prefix)
        return 2
    cols = ['world', 'obstacles', 'laps', 'contact', 'obs_min_m', 'plan_gap_max_m', 'ghost_avoid',
            'max_stop_s', 'stuck_attempts', 'lap_times_s', 'lat_err_max_m',
            'tracks_created', 'exit_reason', 'pass']
    out = args.out or os.path.join(REPO, 'logs', 'tmp', args.prefix + '_summary.csv')
    with open(out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow(r)

    def fm(v, nd=3):
        return 'n/a' if v is None else ('%.*f' % (nd, v))

    print('| world | obs | laps | contact | obstacle min m | plan gap m | ghost avoid | '
          'max stop s | stuck | lap times s | pass |')
    print('|---|---|---|---|---|---|---|---|---|---|---|')
    for r in rows:
        print('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |'
              % (r['world'], r['obstacles'], r['laps'], r['contact'], fm(r['obs_min_m'], 4),
                 fm(r['plan_gap_max_m'], 4), r['ghost_avoid'], fm(r['max_stop_s'], 2),
                 r['stuck_attempts'], r['lap_times_s'] or '-',
                 'yes' if r['pass'] else 'no'))
    ok = [r for r in rows if r['pass']]
    nc = [r for r in rows if r['contact'] == 'no']
    full = [r for r in rows if r['laps'] >= args.laps]
    print('')
    print('runs: %d' % len(rows))
    print('  %d of %d completed %d laps' % (len(full), len(rows), args.laps))
    print('  %d of %d had no obstacle contact' % (len(nc), len(rows)))
    print('  %d of %d met every criterion (%d laps, no contact, standstill under 4.5 s)'
          % (len(ok), len(rows), args.laps))
    print('  ghost-driven avoidance events, total: %d'
          % sum(r['ghost_avoid'] or 0 for r in rows))
    print('  longest standstill across all runs: %s s'
          % fm(max((r['max_stop_s'] or 0) for r in rows), 2))
    gaps = [r['plan_gap_max_m'] for r in rows if r['plan_gap_max_m'] is not None]
    if gaps:
        print('  plan vs measured clearance gap: mean %s m, max %s m, %d of %d runs '
              'under 0.05 m'
              % (fm(sum(gaps) / len(gaps), 4), fm(max(gaps), 4),
                 sum(1 for g in gaps if g < 0.05), len(gaps)))
    print('table: %s' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
