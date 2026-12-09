import argparse
import math
from pathlib import Path
import shutil
import struct
import sys
import tempfile
import zlib

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACE))
import map_session
import precompute_real
import racelib as rl


def save_png(path, canvas):
    def chunk(kind, data):
        return (struct.pack('>I', len(data)) + kind + data
                + struct.pack('>I', zlib.crc32(kind + data)))

    height, width, _ = canvas.shape
    rows = np.zeros((height, width * 3 + 1), dtype=np.uint8)
    rows[:, 1:] = canvas.reshape(height, -1)
    header = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', header)
                     + chunk(b'IDAT', zlib.compress(rows.tobytes())) + chunk(b'IEND', b''))


def render_path(path, map_yaml, trajectory, start, passed):
    free, occupied, resolution, origin, _ = rl.load_map(map_yaml)
    height, width = free.shape
    scale = max(1, min(3, 1200 // max(height, width)))
    canvas = np.full((height, width, 3), (158, 166, 178), dtype=np.uint8)
    canvas[free] = (246, 248, 251)
    canvas[occupied] = (35, 42, 54)
    canvas = canvas.repeat(scale, axis=0).repeat(scale, axis=1)
    rows, cols = canvas.shape[:2]

    def pixels(xy):
        px, py = rl.world_to_pixel(xy[:, 0], xy[:, 1], height, resolution, origin)
        return (np.stack([px, py], axis=1) + .5) * scale - .5

    def paint(points, colour, half_width):
        ix, iy = np.rint(points).astype(int).T
        for dx in range(-half_width, half_width + 1):
            for dy in range(-half_width, half_width + 1):
                x, y = ix + dx, iy + dy
                inside = (x >= 0) & (x < cols) & (y >= 0) & (y < rows)
                canvas[y[inside], x[inside]] = colour

    def draw(points, colour, half_width):
        for a, b in zip(points[:-1], points[1:]):
            length = min(float(np.max(np.abs(b - a))), max(rows, cols))
            line = np.linspace(a, b, max(2, math.ceil(length) + 1))
            paint(line, colour, half_width)

    if len(trajectory) and np.isfinite(trajectory).all():
        route_col = (0, 111, 80) if passed else (207, 57, 49)
        draw(pixels(np.vstack([trajectory, trajectory[:1]])), route_col, 1)
    origin_xy = np.asarray(start[:2])
    marker = pixels(origin_xy[None, :])
    if 0 <= marker[0, 0] < cols and 0 <= marker[0, 1] < rows:
        direction = np.array([math.cos(start[2]), math.sin(start[2])])
        tip = origin_xy + .4 * direction
        normal = np.array([-direction[1], direction[0]])
        blue = (31, 89, 196)
        draw(pixels(np.array([origin_xy, tip])), blue, 1)
        draw(pixels(np.array([tip - .14 * direction + .09 * normal, tip,
                              tip - .14 * direction - .09 * normal])), blue, 1)
        paint(marker, blue, 3)
    save_png(path, canvas)


def main(argv=None):
    ap = argparse.ArgumentParser(description='check a supplied map with the real LIMO PRO path builder')
    ap.add_argument('map_folder', type=Path)
    ap.add_argument('start', nargs=3, type=float, metavar='POSE', help='map X Y YAW in metres and radians')
    args = ap.parse_args(argv)
    if not np.isfinite(args.start).all():
        ap.error('X Y YAW must be finite')

    try:
        source, image = map_session.map_inputs(args.map_folder)
        if not image.is_file() or image.suffix.lower() != '.pgm':
            raise ValueError('map.yaml must point to a PGM in the map folder')
        logs = RACE.parents[1] / 'logs' / 'tmp'
        logs.mkdir(parents=True, exist_ok=True)
        output = Path(tempfile.mkdtemp(prefix='official-map-', dir=logs))
        working_map = output / 'exam'
        working_map.mkdir()
        shutil.copyfile(image, working_map / 'map.pgm')
        meta = yaml.safe_load((source / 'map.yaml').read_text())
        meta['image'] = 'map.pgm'
        working_yaml = working_map / 'map.yaml'
        working_yaml.write_text(yaml.safe_dump(meta))
        result = precompute_real.main([
            '--model', 'PRO', '--map-name', 'exam', '--logdir', str(output),
            '--official-start', *(f'{v:.17f}' for v in args.start)], maps_dir=output)
        state = map_session.read(working_map)
        passed = result == 0 and state.get('stage') == 'ready' and state.get('verdict') == 'PASS'
        path_file = working_map / 'global_path.npz'
        trajectory = rl.load_global_path(path_file)[0]['path_xy'] if path_file.is_file() else []
        picture = output / 'path.png'
        render_path(picture, working_yaml, trajectory, args.start, passed)
        print('PASS' if passed else '거부: 위 경로 생성 로그 또는 precompute_real.md 참조')
        print('PNG: %s' % picture)
        return 0 if passed else 1
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, yaml.YAMLError) as exc:
        print('거부: %s' % exc)
        return 1


if __name__ == '__main__':
    sys.exit(main())
