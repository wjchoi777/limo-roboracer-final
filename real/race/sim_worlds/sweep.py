#!/usr/bin/env python3
import argparse
import copy
import csv
import json
import os
import subprocess
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(RACE))
CONFIG_DIR = os.path.join(os.path.dirname(RACE), 'config')

CANDIDATES = {
    'amcl_A_base': {},
    'amcl_B_light': {
        'race.localization.amcl.max_beams': 90,
        'race.localization.amcl.min_particles': 200,
        'race.localization.amcl.max_particles': 800,
        'race.localization.amcl.resample_interval': 2,
    },
    'amcl_C_lightest': {
        'race.localization.amcl.max_beams': 60,
        'race.localization.amcl.min_particles': 120,
        'race.localization.amcl.max_particles': 500,
        'race.localization.amcl.resample_interval': 3,
    },
}


def set_path(d, dotted, value):
    keys = dotted.split('.')
    cur = d
    for k in keys[:-1]:
        cur = cur.setdefault(k, {})
    cur[keys[-1]] = value


def write_config(base, overrides, out):
    with open(base) as fh:
        cfg = yaml.safe_load(fh)
    cfg = copy.deepcopy(cfg)
    for k, v in overrides.items():
        set_path(cfg, k, v)
    with open(out, 'w') as fh:
        yaml.safe_dump(cfg, fh, sort_keys=False)
    return out


def main():
    ap = argparse.ArgumentParser(
        description='batch-compare a few config candidates on the same worlds')
    ap.add_argument('--worlds', nargs='+', required=True)
    ap.add_argument('--candidates', nargs='*', default=list(CANDIDATES.keys()))
    ap.add_argument('--base-config', default=os.path.join(CONFIG_DIR, 'default_PRO.yaml'))
    ap.add_argument('--mode', default='q2')
    ap.add_argument('--laps', type=int, default=3)
    ap.add_argument('--map-name', default='sim_track')
    ap.add_argument('--harness', default='real/race/tools/run_sim.sh')
    ap.add_argument('--per-run-timeout', type=float, default=900.0)
    ap.add_argument('--total-timeout', type=float, default=9000.0)
    ap.add_argument('--body-length', type=float, default=0.19)
    ap.add_argument('--body-width', type=float, default=0.31)
    ap.add_argument('--tag-prefix', default='sw')
    args = ap.parse_args()

    cfg_dir = os.path.join(REPO, 'logs', 'tmp', 'sweep_cfg')
    os.makedirs(cfg_dir, exist_ok=True)
    rows = []
    t0 = time.time()
    out = os.path.join(REPO, 'logs', 'tmp', '%s_%s.csv'
                       % (args.tag_prefix, time.strftime('%Y%m%d_%H%M%S')))
    jobs = [(c, w) for c in args.candidates for w in args.worlds]
    print('%d candidates x %d worlds = %d runs' % (len(args.candidates), len(args.worlds),
                                                   len(jobs)))
    for cand in args.candidates:
        ov = CANDIDATES[cand]
        cpath = write_config(args.base_config, ov,
                             os.path.join(cfg_dir, 'cfg_%s.yaml' % cand))
        print('')
        print('== %s ==' % cand)
        for k, v in sorted(ov.items()):
            print('   %s = %s' % (k, v))
        for wi, world in enumerate(args.worlds):
            if time.time() - t0 > args.total_timeout:
                print('total timeout reached')
                break
            tag = '%s_%s_%d' % (args.tag_prefix, cand, wi)
            env = dict(os.environ)
            env['WORLD'] = world
            env['LOCK_WAIT'] = '1800'
            cmd = ['bash', args.harness, tag, '--mode', args.mode, '--laps', str(args.laps),
                   '--stall-timeout', '60', '--config', cpath]
            try:
                subprocess.run(cmd, cwd=REPO, env=env, capture_output=True, text=True,
                               timeout=args.per_run_timeout)
            except subprocess.TimeoutExpired:
                pass
            d = os.path.join(REPO, 'logs', 'tmp', tag)
            row = {'candidate': cand, 'world': os.path.basename(world),
                   'laps': 0, 'contact': 'n/a', 'obs_min_m': None, 'max_stop_s': None,
                   'ghost_avoid': None, 'stuck': None, 'lap_times_s': '',
                   'amcl_max_ms': None, 'loc_err_mean_m': None, 'loc_err_max_m': None,
                   'tf_age_max': None, 'exit_reason': 'no result'}
            jf = os.path.join(d, 'race_node_real.json')
            if os.path.isfile(jf):
                with open(jf) as fh:
                    j = json.load(fh)
                row.update({'amcl_max_ms': j.get('amcl_interval_ms_max'),
                            'loc_err_mean_m': j.get('loc_err_mean_m'),
                            'loc_err_max_m': j.get('loc_err_max_m'),
                            'tf_age_max': j.get('tf_age_max'),
                            'laps': j.get('lap_count', 0),
                            'max_stop_s': j.get('max_stop_s'),
                            'ghost_avoid': j.get('ghost_avoid_events'),
                            'stuck': j.get('stuck_attempts'),
                            'exit_reason': j.get('exit_reason'),
                            'lap_times_s': ' / '.join('%.1f' % l['time_s']
                                                      for l in (j.get('laps') or []))})
                chk = os.path.join(d, 'obstacle_check.json')
                subprocess.run([sys.executable,
                                os.path.join(RACE, 'tools', 'sim_obstacle_check.py'),
                                '--csv', os.path.join(d, 'race_raw.csv'), '--world', world,
                                '--map-name', args.map_name, '--out', chk,
                                '--body-length', str(args.body_length),
                                '--body-width', str(args.body_width)],
                               cwd=REPO, capture_output=True, text=True, timeout=300)
                if os.path.isfile(chk):
                    with open(chk) as fh:
                        c = json.load(fh)
                    row['contact'] = 'YES' if c.get('any_contact') else 'no'
                    row['obs_min_m'] = (c.get('worst') or {}).get('distance_m')
            rows.append(row)
            print('   %-22s laps %s contact %-3s obs min %s max stop %s'
                  % (row['world'], row['laps'], row['contact'],
                     'n/a' if row['obs_min_m'] is None else '%.4f' % row['obs_min_m'],
                     'n/a' if row['max_stop_s'] is None else '%.2f' % row['max_stop_s']))
            with open(out, 'w', newline='') as fh:
                w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
                w.writeheader()
                for rr in rows:
                    w.writerow(rr)
    print('')
    def fm(v, nd=3):
        return 'n/a' if v is None else ('%.*f' % (nd, v))
    print('| candidate | world | laps | contact | obs min m | amcl max ms | '
          'loc err mean m | loc err max m | tf age max s | max stop s |')
    print('|---|---|---|---|---|---|---|---|---|---|')
    for r in rows:
        print('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |'
              % (r['candidate'], r['world'], r['laps'], r['contact'],
                 fm(r['obs_min_m'], 4), fm(r['amcl_max_ms'], 0),
                 fm(r['loc_err_mean_m'], 4), fm(r['loc_err_max_m'], 4),
                 fm(r['tf_age_max'], 3), fm(r['max_stop_s'], 2)))
    print('')
    for cand in args.candidates:
        rs = [r for r in rows if r['candidate'] == cand]
        if not rs:
            continue
        full = sum(1 for r in rs if r['laps'] >= args.laps)
        clean = sum(1 for r in rs if r['contact'] == 'no')
        mind = [r['obs_min_m'] for r in rs if r['obs_min_m'] is not None]
        print('%-12s %d/%d full laps, %d/%d no contact, worst obstacle distance %s m'
              % (cand, full, len(rs), clean, len(rs),
                 'n/a' if not mind else '%.4f' % min(mind)))
    print('table: %s' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
