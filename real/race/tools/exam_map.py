#!/usr/bin/env python3
import argparse
import os
import shutil
import sys
import time

import yaml

def find_yaml(src):
    if os.path.isfile(src):
        if not src.endswith(('.yaml', '.yml')):
            raise SystemExit('맵 YAML 이 아니다: %s' % src)
        return src
    if not os.path.isdir(src):
        raise SystemExit('그런 폴더가 없다: %s' % src)
    found = sorted(os.path.join(src, n) for n in os.listdir(src)
                   if n.endswith(('.yaml', '.yml')))
    if not found:
        raise SystemExit('%s 안에 맵 YAML 이 없다' % src)
    if len(found) > 1:
        raise SystemExit('%s 안에 YAML 이 여러 개다, 쓸 파일을 직접 지정한다: %s'
                         % (src, ', '.join(os.path.basename(f) for f in found)))
    return found[0]


def find_image(yaml_path, meta):
    base = os.path.dirname(os.path.abspath(yaml_path))
    named = meta.get('image')
    if isinstance(named, str):
        candidate = os.path.join(base, os.path.basename(named))
        if candidate.lower().endswith('.pgm') and os.path.isfile(candidate):
            return candidate
    images = sorted(os.path.join(base, n) for n in os.listdir(base)
                    if n.lower().endswith('.pgm') and os.path.isfile(os.path.join(base, n)))
    if len(images) == 1:
        return images[0]
    if not images:
        raise SystemExit('맵 이미지를 못 찾았다 (image: %r, %s 안에 PGM 파일 없음)'
                         % (named, base))
    raise SystemExit('이미지가 여러 개다, YAML 의 image 값을 맞춘 뒤 다시 실행한다: %s'
                     % ', '.join(os.path.basename(i) for i in images))


DERIVED = ('global_path.npz', '.path_session.json', 'start_pose.yaml')


def read_bytes(path):
    try:
        with open(path, 'rb') as fh:
            return fh.read()
    except OSError:
        return None


def retire_old_path(dest_dir):
    present = [n for n in DERIVED if os.path.exists(os.path.join(dest_dir, n))]
    if not present:
        return None
    old = os.path.join(dest_dir, 'old', time.strftime('%Y%m%d_%H%M%S'))
    os.makedirs(old, exist_ok=True)
    for name in present:
        shutil.move(os.path.join(dest_dir, name), os.path.join(old, name))
    return old


def copy_map(src, dest_dir):
    yaml_path = find_yaml(src)
    with open(yaml_path) as fh:
        meta = yaml.safe_load(fh)
    if not isinstance(meta, dict):
        raise SystemExit('맵 YAML 을 읽을 수 없다: %s' % yaml_path)
    for key in ('resolution', 'origin'):
        if key not in meta:
            raise SystemExit('맵 YAML 에 %s 가 없다: %s' % (key, yaml_path))
    image_path = find_image(yaml_path, meta)
    image_name = 'map.pgm'
    os.makedirs(dest_dir, exist_ok=True)
    out_image = os.path.join(dest_dir, image_name)
    out_yaml = os.path.join(dest_dir, 'map.yaml')
    before = (read_bytes(out_image), read_bytes(out_yaml))
    if os.path.abspath(image_path) != os.path.abspath(out_image):
        shutil.copyfile(image_path, out_image)
    meta['image'] = image_name
    with open(out_yaml, 'w') as fh:
        yaml.safe_dump(meta, fh, default_flow_style=None, sort_keys=False,
                       allow_unicode=True)
    changed = before != (read_bytes(out_image), read_bytes(out_yaml))
    retired = retire_old_path(dest_dir) if changed else None
    kept = (not changed and os.path.isfile(os.path.join(dest_dir, 'global_path.npz')))
    return {'yaml_in': yaml_path, 'image_in': image_path, 'yaml_out': out_yaml,
            'image_out': out_image, 'resolution': meta['resolution'],
            'origin': meta['origin'], 'changed': changed, 'retired': retired,
            'path_kept': kept}


def main(argv=None):
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.abspath(os.path.join(here, '..', '..', '..'))
    parser = argparse.ArgumentParser()
    parser.add_argument('source')
    parser.add_argument('--map-name', default='exam')
    parser.add_argument('--repo', default=repo)
    args = parser.parse_args(argv)
    dest = os.path.join(args.repo, 'real/race/maps', args.map_name)
    done = copy_map(args.source, dest)
    print('맵 YAML   %s -> %s' % (done['yaml_in'], done['yaml_out']))
    print('맵 이미지 %s -> %s' % (done['image_in'], done['image_out']))
    print('image: %s, resolution %s, origin %s'
          % (os.path.basename(done['image_out']), done['resolution'], done['origin']))
    if done['retired']:
        print('맵이 바뀌어 이전 경로를 치웠다: %s' % done['retired'])
    if done['path_kept']:
        print('같은 맵이다: 이미 계산한 경로를 그대로 쓴다')
    else:
        print('경로는 rr 이 RViz 출발점 클릭으로 새로 계산한다')
    print('다음: rr')
    return 0


if __name__ == '__main__':
    sys.exit(main())
