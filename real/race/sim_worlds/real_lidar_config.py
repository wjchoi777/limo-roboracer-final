#!/usr/bin/env python3
import argparse
import os
import sys

import yaml


def main(argv=None):
    ap = argparse.ArgumentParser(
        description='simulation only: copy a config with the scan topic pointed at the '
                    'degraded real-car-like scan')
    ap.add_argument('source')
    ap.add_argument('out')
    ap.add_argument('--scan-topic', default='/scan_real_like')
    args = ap.parse_args(argv)
    with open(args.source) as fh:
        cfg = yaml.safe_load(fh) or {}
    cfg.setdefault('topics', {})['scan'] = args.scan_topic
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as fh:
        yaml.safe_dump(cfg, fh, sort_keys=False, allow_unicode=True)
    print('%s -> %s (topics.scan: %s)' % (args.source, args.out, args.scan_topic))
    return 0


if __name__ == '__main__':
    sys.exit(main())
