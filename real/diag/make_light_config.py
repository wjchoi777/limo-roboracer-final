#!/usr/bin/env python3
"""Write a lighter copy of a race config, in stages, for a CPU-starved robot.

Stages 1 and 2 are already in the shipped config as of real-v3.1: they were
measured to cost no lap time at all (FINAL_REPORT 8c) and were adopted as
defaults, so running --stage 1 or 2 against the shipped config writes the same
values back. Stage 3 is NOT a default and must not become one: it costs Q1 1.7 s
(FINAL_REPORT 4g). Use it only after real/diag/jetson_load.sh shows the robot
cannot keep up, and re-measure the lap time afterwards.

usage: make_light_config.py --stage 1|2|3 <in.yaml> <out.yaml>

The stages are ordered by measured cost and by how much behaviour they change.
Nothing here touches the original file, the driver, or any installed package.
Measured on x86 (logs/tmp/final/load_x86.csv, run CSVs): the race node is one
full core, the scan callback is 78-93 ms of it and the planner 0.1-9 ms, so the
early stages cut the scan pipeline, not the planner.
"""
import argparse
import copy
import sys

import yaml

STAGES = {
    1: {
        'note': ('already the shipped default since real-v3.1. '
                 'Scan alignment search grid: 45.1 ms -> 22.7 ms per scan measured '
                 '(logs/tmp/final/scan_bench.py). The cost is the pose grid, not the '
                 'point count, so max_points is left alone'),
        'set': [
            (['race', 'obs2', 'align', 'fine_steps'], 2),
            (['race', 'obs2', 'align', 'coarse_trans_m'], 0.07),
            (['race', 'obs2', 'align', 'coarse_rot_rad'], 0.0436),
        ],
    },
    2: {
        'note': ('already the shipped default since real-v3.1. '
                 'See less of the track each scan: shorter detection range, coarser cells'),
        'set': [
            (['race', 'obs2', 'range_from_speed', 'max_m'], 3.0),
            (['race', 'obstacles', 'range_m'], 3.0),
            (['race', 'obstacles', 'cell_m'], 0.07),
            (['race', 'obstacles', 'max_cells'], 90),
            (['race', 'obs2', 'cluster_min_points'], 4),
        ],
    },
    3: {
        'note': ('cheaper planning and control: coarser footprint checks, fewer rollouts, 20 Hz. '
                 'NOT a default: measured Q1 +1.7 s'),
        'set': [
            (['race', 'obs2', 'frenet', 'check_stride'], 2),
            (['race', 'obs2', 'plan', 'check_stride'], 2),
            (['race', 'obs2', 'plan', 'rollout_candidates'], 2),
            (['race', 'obs2', 'rollout', 'rollout_candidates'], 2),
            (['race', 'control', 'rate_hz'], 20.0),
        ],
    },
}


def put(cfg, path, value):
    node = cfg
    for key in path[:-1]:
        if key not in node or not isinstance(node[key], dict):
            raise SystemExit('config has no %s' % '.'.join(path))
        node = node[key]
    if path[-1] not in node:
        raise SystemExit('config has no %s' % '.'.join(path))
    old = node[path[-1]]
    node[path[-1]] = value
    return old


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--stage', type=int, required=True, choices=sorted(STAGES))
    ap.add_argument('source')
    ap.add_argument('out')
    args = ap.parse_args()

    with open(args.source) as fh:
        cfg = yaml.safe_load(fh)
    if not isinstance(cfg, dict):
        raise SystemExit('%s is not a config mapping' % args.source)
    out = copy.deepcopy(cfg)
    applied = []
    for stage in range(1, args.stage + 1):
        for path, value in STAGES[stage]['set']:
            old = put(out, path, value)
            applied.append((stage, '.'.join(path), old, value))
    with open(args.out, 'w') as fh:
        yaml.safe_dump(out, fh, sort_keys=False, allow_unicode=True)
    print('wrote %s from %s' % (args.out, args.source))
    for stage in range(1, args.stage + 1):
        print('stage %d: %s' % (stage, STAGES[stage]['note']))
    for stage, key, old, new in applied:
        print('  [%d] %-44s %s -> %s' % (stage, key, old, new))
    print('')
    print('check the drive with: plan_age_max, plan_ms_max, tick_dt_p99, max_stop_s,')
    print('and real/diag/jetson_load.sh for the per-process CPU.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
