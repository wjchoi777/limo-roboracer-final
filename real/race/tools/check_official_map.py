import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import shutil
import struct
import sys
import tempfile
import webbrowser
import zlib

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACE))
import map_session
import precompute_real
import racelib as rl


def png_bytes(canvas):
    def chunk(kind, data):
        return (struct.pack('>I', len(data)) + kind + data
                + struct.pack('>I', zlib.crc32(kind + data)))

    height, width, _ = canvas.shape
    rows = np.zeros((height, width * 3 + 1), dtype=np.uint8)
    rows[:, 1:] = canvas.reshape(height, -1)
    header = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', header)
            + chunk(b'IDAT', zlib.compress(rows.tobytes())) + chunk(b'IEND', b''))


def map_canvas(free, occupied):
    canvas = np.full((*free.shape, 3), (158, 166, 178), dtype=np.uint8)
    canvas[free] = (246, 248, 251)
    canvas[occupied] = (35, 42, 54)
    return canvas


def pose_from_drag(drag, free, resolution, origin):
    if not isinstance(drag, list) or len(drag) != 4:
        raise ValueError('출발 위치와 방향을 함께 선택하세요.')
    x, y, end_x, end_y = map(float, drag)
    height, width = free.shape
    if not np.isfinite([x, y, end_x, end_y]).all():
        raise ValueError('맵에서 출발 위치와 방향을 다시 선택하세요.')
    if not (0 <= x < width and 0 <= y < height and free[math.floor(y), math.floor(x)]):
        raise ValueError('맵의 밝은 주행 가능 영역에서 출발점을 선택하세요.')
    if math.hypot(end_x - x, end_y - y) < .2:
        raise ValueError('출발점에서 진행 방향으로 드래그하세요.')
    wx, wy = rl.pixel_to_world(x - .5, y - .5, height, resolution, origin)
    return wx, wy, math.atan2(y - end_y, end_x - x)


def pick_start(map_yaml):
    free, occupied, resolution, origin, _ = rl.load_map(map_yaml)
    if not math.isfinite(resolution) or resolution <= 0 or not np.isfinite(origin).all():
        raise ValueError('맵 해상도와 원점을 확인하세요.')
    page = Path(__file__).with_name('official_map_picker.html').read_bytes()
    image = png_bytes(map_canvas(free, occupied))
    start = None

    class Picker(BaseHTTPRequestHandler):
        def send_body(self, body, content_type, status=200):
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/':
                self.send_body(page, 'text/html; charset=utf-8')
            elif self.path == '/map.png':
                self.send_body(image, 'image/png')
            else:
                self.send_error(404)

        def do_POST(self):
            nonlocal start
            if self.path != '/start':
                self.send_error(404)
                return
            if (self.headers.get('Origin') != url.rstrip('/')
                    or self.headers.get_content_type() != 'application/json'):
                self.send_error(403)
                return
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 256:
                    raise ValueError('선택 데이터가 올바르지 않습니다.')
                pose = pose_from_drag(json.loads(self.rfile.read(size)), free, resolution, origin)
            except (ValueError, TypeError) as exc:
                self.send_body(str(exc).encode(), 'text/plain; charset=utf-8', 400)
                return
            self.send_body('선택 완료. 터미널에서 경로 검사 결과를 확인하세요.'.encode(),
                           'text/plain; charset=utf-8')
            start = pose

        def log_message(self, *_):
            pass

    with ThreadingHTTPServer(('127.0.0.1', 0), Picker) as server:
        server.timeout = .25
        url = f'http://127.0.0.1:{server.server_port}/'
        print(f'출발 자세 선택: {url}', flush=True)
        if sys.platform in ('darwin', 'win32') or os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY'):
            try:
                webbrowser.open(url)
            except webbrowser.Error:
                pass
        while start is None:
            server.handle_request()
    return start


def render_path(path, map_yaml, trajectory, start, passed):
    free, occupied, resolution, origin, _ = rl.load_map(map_yaml)
    height, width = free.shape
    scale = max(1, min(3, 1200 // max(height, width)))
    canvas = map_canvas(free, occupied).repeat(scale, axis=0).repeat(scale, axis=1)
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
    path.write_bytes(png_bytes(canvas))


def main(argv=None):
    ap = argparse.ArgumentParser(description='check a supplied map with the real LIMO PRO path builder')
    ap.add_argument('map_folder', type=Path)
    ap.add_argument('start', nargs='*', type=float, metavar='POSE',
                    help='optional map X Y YAW in metres and radians')
    args = ap.parse_args(argv)
    if args.start and (len(args.start) != 3 or not np.isfinite(args.start).all()):
        ap.error('supply either the map folder alone or three finite X Y YAW values')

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
        start = args.start or pick_start(working_yaml)
        result = precompute_real.main([
            '--model', 'PRO', '--map-name', 'exam', '--logdir', str(output),
            '--official-start', *(f'{v:.17f}' for v in start)], maps_dir=output)
        state = map_session.read(working_map)
        passed = result == 0 and state.get('stage') == 'ready' and state.get('verdict') == 'PASS'
        path_file = working_map / 'global_path.npz'
        trajectory = rl.load_global_path(path_file)[0]['path_xy'] if path_file.is_file() else []
        picture = output / 'path.png'
        render_path(picture, working_yaml, trajectory, start, passed)
        print('PASS' if passed else '거부: 위 경로 생성 로그 또는 precompute_real.md 참조')
        print('PNG: %s' % picture)
        return 0 if passed else 1
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, yaml.YAMLError) as exc:
        print('거부: %s' % exc)
        return 1
    except KeyboardInterrupt:
        print('\n경로 검사를 취소했습니다.')
        return 130


if __name__ == '__main__':
    sys.exit(main())
