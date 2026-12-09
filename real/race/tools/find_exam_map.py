#!/usr/bin/env python3
import argparse
import os
import sys

import yaml

REQUIRED = ('resolution', 'origin')
MAX_DEPTH = 4


def roots(user=None, home=None):
    user = user or os.environ.get('USER') or ''
    home = home or os.path.expanduser('~')
    out = []
    media = os.path.join('/media', user)
    if user and os.path.isdir(media):
        for name in sorted(os.listdir(media)):
            path = os.path.join(media, name)
            if os.path.isdir(path):
                out.append(path)
    downloads = os.path.join(home, 'Downloads')
    if os.path.isdir(downloads):
        out.append(downloads)
    return out


def is_map_yaml(path):
    try:
        with open(path) as fh:
            meta = yaml.safe_load(fh)
    except (OSError, ValueError, yaml.YAMLError):
        return None
    if not isinstance(meta, dict):
        return None
    if any(key not in meta for key in REQUIRED):
        return None
    return meta


def pgm_for(yaml_path, meta):
    base = os.path.dirname(os.path.abspath(yaml_path))
    named = meta.get('image')
    if isinstance(named, str):
        candidate = os.path.join(base, os.path.basename(named))
        if candidate.lower().endswith('.pgm') and os.path.isfile(candidate):
            return candidate
    found = sorted(os.path.join(base, n) for n in os.listdir(base)
                   if n.lower().endswith('.pgm') and os.path.isfile(os.path.join(base, n)))
    if len(found) == 1:
        return found[0]
    return None


def pairs(search_roots):
    out = []
    for root in search_roots:
        depth0 = root.rstrip(os.sep).count(os.sep)
        for dirpath, dirnames, filenames in os.walk(root):
            if dirpath.rstrip(os.sep).count(os.sep) - depth0 >= MAX_DEPTH:
                dirnames[:] = []
            for name in sorted(filenames):
                if not name.lower().endswith(('.yaml', '.yml')):
                    continue
                path = os.path.join(dirpath, name)
                meta = is_map_yaml(path)
                if meta is None:
                    continue
                pgm = pgm_for(path, meta)
                if pgm:
                    out.append((path, pgm))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(
        description='find exactly one exam map (YAML + PGM) on the USB or in Downloads')
    ap.add_argument('--root', action='append', default=None)
    args = ap.parse_args(argv)
    search = args.root if args.root else roots()
    if not search:
        print('맵을 찾을 폴더가 없다 (/media/$USER, ~/Downloads). 경로를 직접 준다: sp <맵폴더>',
              file=sys.stderr)
        return 1
    found = pairs(search)
    if len(found) == 1:
        print(found[0][0])
        return 0
    if not found:
        print('맵(YAML + PGM 짝)을 못 찾았다. 찾아본 곳: %s' % ', '.join(search), file=sys.stderr)
        print('경로를 직접 준다: sp <맵폴더>', file=sys.stderr)
        return 1
    print('맵 후보가 %d 개다. 쓸 것을 직접 준다: sp <아래 경로 하나>' % len(found), file=sys.stderr)
    for yaml_path, pgm in found:
        print('  %s  (+ %s)' % (yaml_path, os.path.basename(pgm)), file=sys.stderr)
    return 1


if __name__ == '__main__':
    sys.exit(main())
