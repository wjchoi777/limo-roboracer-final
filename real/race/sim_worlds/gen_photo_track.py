#!/usr/bin/env python3
"""Build a map, a Gazebo world and start poses from a plotted track outline.

The plot is a matplotlib figure of an 8 x 8 m test track drawn from photos:
dark outline = duct walls, blue line = clockwise path, gold bars = the two
start lines, red squares = example cone spots. Axis ticks give the scale.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import yaml
from PIL import Image
from matplotlib.path import Path as MplPath

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, RACE)
import racelib as rl
import gen_tight_track as gt


def masks(img):
    r, g, b = (img[:, :, i].astype(int) for i in range(3))
    dark = (r + g + b) < 200
    blue = (b > 150) & (r < 80) & (g > 70) & (g < 140)
    gold = (r > 150) & (g > 100) & (g < 160) & (b < 60)
    red = (r > 200) & (g < 120) & (b < 80)
    return dark, blue, gold, red


def frame_and_scale(dark):
    h, w = dark.shape
    rows = [y for y in range(h) if dark[y].sum() > 0.6 * w]
    cols = [x for x in range(w) if dark[:, x].sum() > 0.6 * h]
    top, bottom, left, right = rows[0], rows[-1], cols[0], cols[-1]

    def centres(idx):
        out, run = [], []
        for v in idx:
            if run and v != run[-1] + 1:
                out.append(0.5 * (run[0] + run[-1]))
                run = []
            run.append(v)
        if run:
            out.append(0.5 * (run[0] + run[-1]))
        return out

    xt = centres([x for x in range(w) if dark[bottom + 1:bottom + 8, x].sum() >= 5])
    yt = centres([y for y in range(h) if dark[y, left - 8:left - 1].sum() >= 5])
    return (top, bottom, left, right), xt, yt


def to_metres(px, py, xt, yt, xv, yv):
    sx = (xv[-1] - xv[0]) / (xt[-1] - xt[0])
    sy = (yv[-1] - yv[0]) / (yt[-1] - yt[0])
    return xv[0] + (np.asarray(px) - xt[0]) * sx, yv[0] + (np.asarray(py) - yt[0]) * sy


def order_loop(pts, bins=720):
    c = pts.mean(axis=0)
    ang = np.arctan2(pts[:, 1] - c[1], pts[:, 0] - c[0])
    k = ((ang + math.pi) / (2 * math.pi) * bins).astype(int) % bins
    out = []
    for b in range(bins):
        sel = pts[k == b]
        if len(sel):
            out.append(sel.mean(axis=0))
    return np.asarray(out)


def boundaries(walls, loop, bins=720):
    """Per bearing from the loop centre: the wall just inside the path and just outside it."""
    c = loop.mean(axis=0)
    def polar(p):
        a = np.arctan2(p[:, 1] - c[1], p[:, 0] - c[0])
        return ((a + math.pi) / (2 * math.pi) * bins).astype(int) % bins, np.hypot(p[:, 0] - c[0], p[:, 1] - c[1])
    lb, lr = polar(loop)
    rp = np.full(bins, np.nan)
    for b in range(bins):
        sel = lr[lb == b]
        if len(sel):
            rp[b] = sel.mean()
    idx = np.arange(bins)
    ok = np.isfinite(rp)
    rp = np.interp(idx, idx[ok], rp[ok], period=bins)
    wb, wr = polar(walls)
    rin = np.full(bins, np.nan)
    rout = np.full(bins, np.nan)
    for b in range(bins):
        r = wr[wb == b]
        a = r[r < rp[b]]
        o = r[r > rp[b]]
        if len(a):
            rin[b] = a.max()
        if len(o):
            rout[b] = o.min()
    for arr in (rin, rout):
        ok = np.isfinite(arr)
        arr[:] = np.interp(idx, idx[ok], arr[ok], period=bins)
    ang = (idx + 0.5) / bins * 2 * math.pi - math.pi
    ring = lambda r: np.stack([c[0] + r * np.cos(ang), c[1] + r * np.sin(ang)], 1)
    return ring(rin), ring(rout)


def signed_area(p):
    x, y = p[:, 0], p[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def blobs(mask):
    lab, n = rl.label_components(mask)
    out = []
    for k in range(1, n + 1):
        ys, xs = np.nonzero(lab == k)
        if len(xs) >= 20:
            out.append((xs, ys))
    return out


def dilate(mask, r):
    out = mask.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                out |= np.roll(np.roll(mask, dy, 0), dx, 1)
    return out


def erode(mask, r):
    return ~dilate(~mask, r)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--image', required=True)
    ap.add_argument('--map-name', default='photo88')
    ap.add_argument('--x-range', type=float, nargs=2, default=(-4.0, 4.0))
    ap.add_argument('--y-range', type=float, nargs=2, default=(-4.0, 4.0))
    ap.add_argument('--exclude', type=int, nargs=4, action='append', default=[],
                    metavar=('X0', 'Y0', 'X1', 'Y1'), help='pixel box to ignore (legend)')
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--close-m', type=float, default=0.30)
    ap.add_argument('--wall-thickness', type=float, default=0.10)
    ap.add_argument('--wall-height', type=float, default=0.30)
    ap.add_argument('--spawn-offset', type=float, default=1.0)
    ap.add_argument('--path-step', type=float, default=0.05)
    ap.add_argument('--map-dir', default=None)
    ap.add_argument('--world-out', default=None)
    args = ap.parse_args(argv)
    t0 = time.time()

    img = np.asarray(Image.open(args.image).convert('RGB'))
    dark, blue, gold, red = masks(img)
    (top, bottom, left, right), xt, yt = frame_and_scale(dark)
    inner = np.zeros_like(dark)
    inner[top + 4:bottom - 3, left + 4:right - 3] = True
    for x0, y0, x1, y1 in args.exclude:
        inner[y0:y1 + 1, x0:x1 + 1] = False
    xv = np.linspace(args.x_range[0], args.x_range[1], len(xt))
    yv = np.linspace(args.y_range[1], args.y_range[0], len(yt))

    def pix(mask):
        ys, xs = np.nonzero(mask & inner)
        mx, my = to_metres(xs, ys, xt, yt, xv, yv)
        return np.stack([mx, my], 1)

    wall_pts = pix(dark)
    path_pts = pix(blue)
    loop = order_loop(path_pts)
    if signed_area(loop) > 0:
        loop = loop[::-1]
    loop = rl.resample_closed(loop, 600, smooth_win=9, smooth_iters=2)

    starts = []
    for xs, ys in blobs(gold & inner):
        mx, my = to_metres(xs, ys, xt, yt, xv, yv)
        c = np.array([float(np.mean(mx)), float(np.mean(my))])
        i = int(np.argmin(np.hypot(loop[:, 0] - c[0], loop[:, 1] - c[1])))
        starts.append(i)
    if len(starts) < 2:
        raise SystemExit('expected two gold start lines, found %d' % len(starts))
    xmin_start = min(starts, key=lambda i: loop[i, 0])
    loop = np.roll(loop, -xmin_start, axis=0)
    starts = sorted(((i - xmin_start) % len(loop)) for i in starts)

    cones = []
    for xs, ys in blobs(red & inner):
        mx, my = to_metres(xs, ys, xt, yt, xv, yv)
        cones.append([float(np.mean(mx)), float(np.mean(my))])

    p0 = loop[0]
    d0 = loop[1] - loop[0]
    h0 = math.atan2(d0[1], d0[0])
    c, s = math.cos(-h0), math.sin(-h0)

    def tf(p):
        p = np.asarray(p, dtype=float).reshape(-1, 2) - p0
        return np.stack([c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1]], 1)

    loop_m = tf(loop)
    walls_m = tf(wall_pts)
    cones_m = tf(cones) if cones else np.zeros((0, 2))

    res = args.resolution
    pad = 0.6
    inner_poly, outer_poly = boundaries(walls_m, loop_m)
    lo = np.minimum(outer_poly.min(0), loop_m.min(0)) - pad
    hi = np.maximum(outer_poly.max(0), loop_m.max(0)) + pad
    origin = (math.floor(lo[0] / res) * res, math.floor(lo[1] / res) * res)
    w = int(math.ceil((hi[0] - origin[0]) / res)) + 1
    h = int(math.ceil((hi[1] - origin[1]) / res)) + 1
    gx, gy = np.meshgrid(origin[0] + (np.arange(w) + 0.5) * res,
                         origin[1] + (np.arange(h) + 0.5) * res)
    cells = np.stack([gx.ravel(), gy.ravel()], 1)
    free = (MplPath(outer_poly).contains_points(cells)
            & ~MplPath(inner_poly).contains_points(cells)).reshape(h, w)
    band = dilate(free, max(1, int(round(args.wall_thickness / res)))) & ~free

    map_dir = args.map_dir or os.path.join(RACE, 'maps', args.map_name)
    world_out = args.world_out or os.path.join(HERE, 'generated_tight',
                                               '%s.world' % args.map_name)
    os.makedirs(map_dir, exist_ok=True)
    os.makedirs(os.path.dirname(world_out), exist_ok=True)
    rl.save_pgm(os.path.join(map_dir, 'map.pgm'),
                np.where(free, 255, 0).astype(np.uint8)[::-1, :])
    with open(os.path.join(map_dir, 'map.yaml'), 'w') as fh:
        fh.write('image: map.pgm\nmode: trinary\nresolution: %.3f\n'
                 'origin: [%.6f, %.6f, 0]\nnegate: 0\noccupied_thresh: 0.65\n'
                 'free_thresh: 0.196\n' % (res, origin[0], origin[1]))
    seg = np.linalg.norm(np.diff(np.vstack([loop_m, loop_m[:1]]), axis=0), axis=1)
    lap = float(seg.sum())
    traj = rl.resample_closed(loop_m, max(40, int(lap / args.path_step)))
    np.save(os.path.join(map_dir, 'map_traj.npy'), traj)
    np.save(os.path.join(map_dir, 'map_traj_odom.npy'), traj + np.array([0.0, args.spawn_offset]))
    start = {
        'map_name': args.map_name,
        'created': time.strftime('%Y-%m-%dT%H:%M:%S'),
        'frame': 'map',
        'mapping_start': {'map': [0.0, 0.0, 0.0], 'odom': [0.0, float(args.spawn_offset), 0.0]},
        'mapping_end': {'map': [0.0, 0.0, 0.0], 'odom': [0.0, float(args.spawn_offset), 0.0]},
        'race_initial': [0.0, 0.0, 0.0],
        'traj_length_m': lap,
        'odom_topic': '/odom',
        'note': 'track from a plotted outline: map frame is the world frame shifted by the spawn offset',
    }
    with open(os.path.join(map_dir, 'start_pose.yaml'), 'w') as fh:
        yaml.safe_dump(start, fh, sort_keys=False)

    hd = np.arctan2(np.roll(loop_m[:, 1], -1) - loop_m[:, 1],
                    np.roll(loop_m[:, 0], -1) - loop_m[:, 0])
    cum = np.r_[0.0, np.cumsum(seg)][:-1]
    info = {'lap_m': lap, 'clockwise': signed_area(loop_m) < 0,
            'starts': [{'s_m': float(cum[i]), 'map': [float(loop_m[i, 0]), float(loop_m[i, 1]),
                                                      float(hd[i])],
                        'world': [float(loop_m[i, 0]), float(loop_m[i, 1] + args.spawn_offset),
                                  float(hd[i])]} for i in starts],
            'cones_map': cones_m.tolist(),
            'source_image': os.path.basename(args.image)}
    field = rl.WallField(free, res, origin, max_dist=4.0)
    clr = field.clearance_pts(loop_m)
    _, nrm = rl.compute_normals(loop_m)
    lb, rb = [], []
    for p, n in zip(loop_m, nrm):
        px_, py_, nx_, ny_ = float(p[0]), float(p[1]), float(n[0]), float(n[1])
        lb.append(rl.ray_free_len(field, px_, py_, nx_, ny_, 3.0))
        rb.append(rl.ray_free_len(field, px_, py_, -nx_, -ny_, 3.0))
    width = np.asarray(lb) + np.asarray(rb)
    kap = np.abs(rl.path_curvature(loop_m))
    info.update({'width_min_m': float(width.min()), 'width_median_m': float(np.median(width)),
                 'width_max_m': float(width.max()), 'path_clearance_min_m': float(clr.min()),
                 'path_kappa_max': float(kap.max())})
    with open(os.path.join(map_dir, 'track_info.json'), 'w') as fh:
        json.dump(info, fh, indent=2)

    boxes = gt.boxes_from_cells(band, origin, res, args.wall_height, 'wall')
    span = loop_m.max(0) - loop_m.min(0)
    mid = 0.5 * (loop_m.max(0) + loop_m.min(0))
    floor = ('floor', float(mid[0]), float(mid[1] + args.spawn_offset), -0.05, 0.0,
             float(span[0] + 4.0), float(span[1] + 4.0), 0.1)
    parts = [gt.WORLD_HEAD % (args.map_name, '%s_map' % args.map_name)]
    for name, x, y, z, yaw, sx_, sy_, sz in [floor] + [
            (b[0], b[1], b[2] + args.spawn_offset, b[3], b[4], b[5], b[6], b[7]) for b in boxes]:
        parts.append(gt.BOX % (name, x, y, z, yaw, sx_, sy_, sz, name, x, y, z, yaw, sx_, sy_, sz))
    parts.append(gt.WORLD_TAIL)
    with open(world_out, 'w') as fh:
        fh.write(''.join(parts))

    print('track %s: lap %.2f m, clockwise %s, corridor %.2f / %.2f / %.2f m (min/median/max), '
          'path clearance min %.3f m, path kappa max %.2f'
          % (args.map_name, lap, info['clockwise'], info['width_min_m'], info['width_median_m'],
             info['width_max_m'], info['path_clearance_min_m'], info['path_kappa_max']))
    for k, st in enumerate(info['starts']):
        print('start %d: s %.2f m, map (%.3f, %.3f, %.3f)' % (k, st['s_m'], *st['map']))
    print('cones (map): %s' % ', '.join('(%.2f, %.2f)' % tuple(c_) for c_ in info['cones_map']))
    print('map %dx%d at %.3f m, world %s with %d wall boxes, %.1f s'
          % (w, h, res, world_out, len(boxes), time.time() - t0))
    return 0


if __name__ == '__main__':
    sys.exit(main())
