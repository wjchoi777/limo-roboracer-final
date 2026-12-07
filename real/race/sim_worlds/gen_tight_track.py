#!/usr/bin/env python3
import argparse
import math
import os
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(RACE))
sys.path.insert(0, RACE)
import racelib as rl

WORLD_HEAD = """<?xml version='1.0' encoding='utf-8'?>
<sdf version="1.6">
  <world name="%s">
    <gravity>0 0 -9.8</gravity>
    <physics type="ode">
      <real_time_update_rate>250</real_time_update_rate>
      <max_step_size>0.004</max_step_size>
    </physics>
    <scene>
      <ambient>0.85 0.85 0.85 1</ambient>
      <background>0.65 0.68 0.72 1</background>
      <shadows>false</shadows>
    </scene>
    <model name="%s">
      <static>true</static>
      <link name="map">
"""

WORLD_TAIL = """      </link>
    </model>
  </world>
</sdf>
"""

BOX = """        <collision name="%s">
          <pose>%.6f %.6f %.6f 0 0 %.6f</pose>
          <geometry>
            <box>
              <size>%.6f %.6f %.6f</size>
            </box>
          </geometry>
        </collision>
        <visual name="%s">
          <pose>%.6f %.6f %.6f 0 0 %.6f</pose>
          <geometry>
            <box>
              <size>%.6f %.6f %.6f</size>
            </box>
          </geometry>
          <cast_shadows>false</cast_shadows>
          <material>
            <ambient>0.13 0.22 0.32 1</ambient>
            <diffuse>0.13 0.22 0.32 1</diffuse>
            <specular>0 0 0 1</specular>
          </material>
        </visual>
"""


def centerline(r1, r2, dist, step):
    if r2 < r1:
        raise ValueError('wide radius must not be smaller than the tight radius')
    if dist <= (r2 - r1):
        raise ValueError('centre distance must exceed the radius difference')
    phi = math.acos(-(r2 - r1) / dist)
    c1 = np.array([0.0, 0.0])
    c2 = np.array([dist, 0.0])
    n_lo = np.array([math.cos(-phi), math.sin(-phi)])
    n_hi = np.array([math.cos(phi), math.sin(phi)])
    pts = []

    def arc(c, r, a0, a1):
        span = a1 - a0
        n = max(2, int(abs(span) * r / step))
        for i in range(n):
            a = a0 + span * (i / float(n))
            pts.append(c + r * np.array([math.cos(a), math.sin(a)]))

    def line(p0, p1):
        d = p1 - p0
        n = max(2, int(float(np.linalg.norm(d)) / step))
        for i in range(n):
            pts.append(p0 + d * (i / float(n)))

    line(c1 + r1 * n_lo, c2 + r2 * n_lo)
    arc(c2, r2, -phi, phi)
    line(c2 + r2 * n_hi, c1 + r1 * n_hi)
    arc(c1, r1, phi, 2.0 * math.pi - phi)
    return np.asarray(pts, dtype=np.float64)


def segment_centerline(segs, step):
    def leg(hdg, seg):
        if seg[0] == 's':
            u = np.array([math.cos(hdg), math.sin(hdg)])
            return u * float(seg[1]), hdg, float(seg[1])
        r, turn = float(seg[1]), math.radians(float(seg[2]))
        sign = 1.0 if turn >= 0.0 else -1.0
        local = np.array([r * math.sin(abs(turn)), sign * r * (1.0 - math.cos(turn))])
        c, sn = math.cos(hdg), math.sin(hdg)
        return (np.array([c * local[0] - sn * local[1], sn * local[0] + c * local[1]]),
                hdg + turn, r * abs(turn))

    free = [i for i, seg in enumerate(segs) if seg[0] == 's' and seg[1] is None]
    if len(free) != 2:
        raise ValueError('a closed segment track needs exactly two free straights')
    base = np.zeros(2)
    cols = [np.zeros(2), np.zeros(2)]
    hdg = 0.0
    for i, seg in enumerate(segs):
        use = ('s', 0.0) if (seg[0] == 's' and seg[1] is None) else seg
        d, hdg, _ = leg(hdg, use)
        base = base + d
        if seg[0] == 's' and seg[1] is None:
            u = np.array([math.cos(hdg), math.sin(hdg)])
            cols[free.index(i)] = cols[free.index(i)] + u
    lengths = np.linalg.solve(np.stack(cols, axis=1), -base)
    if np.any(lengths <= 0.0):
        raise ValueError('segment layout does not close with positive straights: %s'
                         % lengths)
    solved = []
    k = 0
    for seg in segs:
        if seg[0] == 's' and seg[1] is None:
            solved.append(('s', float(lengths[k])))
            k += 1
        else:
            solved.append(seg)
    pts = []
    pos = np.zeros(2)
    hdg = 0.0
    for seg in solved:
        if seg[0] == 's':
            u = np.array([math.cos(hdg), math.sin(hdg)])
            n = max(2, int(float(seg[1]) / step))
            for i in range(n):
                pts.append(pos + u * (float(seg[1]) * i / n))
            pos = pos + u * float(seg[1])
        else:
            r, turn = float(seg[1]), math.radians(float(seg[2]))
            sign = 1.0 if turn >= 0.0 else -1.0
            ctr = pos + sign * r * np.array([-math.sin(hdg), math.cos(hdg)])
            a0 = math.atan2(pos[1] - ctr[1], pos[0] - ctr[0])
            n = max(2, int(r * abs(turn) / step))
            for i in range(n):
                a = a0 + turn * (i / float(n))
                pts.append(ctr + r * np.array([math.cos(a), math.sin(a)]))
            a = a0 + turn
            pos = ctr + r * np.array([math.cos(a), math.sin(a)])
            hdg = hdg + turn
    return np.asarray(pts, dtype=np.float64), solved


def ellipse_centerline(tight_radius, aspect, step):
    b = float(tight_radius) * float(aspect)
    a = b * float(aspect)
    per = math.pi * (3.0 * (a + b) - math.sqrt((3.0 * a + b) * (a + 3.0 * b)))
    n = max(64, int(per / step))
    t = np.linspace(0.0, 2.0 * math.pi, 8 * n, endpoint=False)
    raw = np.stack([a * np.cos(t), b * np.sin(t)], axis=1)
    return rl.resample_closed(raw, n), a, b


def rotate_to_start(pts, start_index):
    return align_to_origin(np.roll(pts, -int(start_index), axis=0))


def arc_window(center, window_m):
    seg = np.linalg.norm(np.roll(center, -1, axis=0) - center, axis=1)
    ds = float(seg.mean())
    win = int(round(float(window_m) / max(ds, 1e-9)))
    return win + 1 if win % 2 == 0 else win


def start_taper(center, clear_m):
    seg = np.linalg.norm(np.roll(center, -1, axis=0) - center, axis=1)
    arc = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    total = float(arc[-1] + seg[-1])
    gap = np.minimum(arc, total - arc)
    return np.clip(gap / max(float(clear_m), 1e-6), 0.0, 1.0)


def align_to_origin(pts):
    p = np.asarray(pts, dtype=np.float64)
    yaw = math.atan2(p[1, 1] - p[0, 1], p[1, 0] - p[0, 0])
    c, s = math.cos(-yaw), math.sin(-yaw)
    q = p - p[0]
    return np.stack([c * q[:, 0] - s * q[:, 1], s * q[:, 0] + c * q[:, 1]], axis=1)


def self_distance(center, ignore_m, lon_window):
    c = np.asarray(center, dtype=np.float64)
    n = len(c)
    tan, nrm = rl.compute_normals(c)
    seg = np.linalg.norm(np.roll(c, -1, axis=0) - c, axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(s[-1])
    along = np.abs(s[:n][:, None] - s[:n][None, :])
    along = np.minimum(along, total - along)
    dx = c[None, :, 0] - c[:, None, 0]
    dy = c[None, :, 1] - c[:, None, 1]
    lon = dx * tan[:, None, 0] + dy * tan[:, None, 1]
    lat = dx * nrm[:, None, 0] + dy * nrm[:, None, 1]
    ok = (along > float(ignore_m)) & (np.abs(lon) < float(lon_window))
    big = np.full((n, n), total)
    return np.where(ok, np.abs(lat), big).min(axis=1)


def half_widths(center, tight, wide, smooth_win, wall, keep_m, ignore_m,
                lon_window, asym=0.0, asym_phase=0.0):
    k = np.abs(rl.curvature_windowed(center, 0.18))
    u = k / max(float(k.max()), 1e-9)
    u = rl.smooth_circ(u, int(smooth_win)) if int(smooth_win) >= 3 else u
    u = np.clip(u / max(float(u.max()), 1e-9), 0.0, 1.0)
    h = wide + (tight - wide) * u
    if float(asym) > 0.0:
        seg = np.linalg.norm(np.roll(center, -1, axis=0) - center, axis=1)
        arc = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
        total = float(arc[-1] + seg[-1])
        wave = np.cos(2.0 * math.pi * arc / total + float(asym_phase))
        h = tight + (h - tight) * (1.0 + float(asym) * wave)
    h = np.maximum(h, tight)
    room = 0.5 * self_distance(center, ignore_m, lon_window) - wall - float(keep_m)
    h = np.minimum(h, np.maximum(room, tight))
    return rl.smooth_circ(h, 9)


def apply_bottlenecks(center, half, specs, taper):
    if not specs:
        return half, []
    seg = np.linalg.norm(np.roll(center, -1, axis=0) - center, axis=1)
    arc = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    total = float(arc[-1] + seg[-1])
    out = np.array(half, dtype=np.float64)
    report = []
    for spec in specs:
        parts = str(spec).split(':')
        if len(parts) != 3:
            raise ValueError('bottleneck wants FRAC:LENGTH:WIDTH, got %r' % spec)
        frac, length, width = (float(v) for v in parts)
        s0 = (frac % 1.0) * total
        gap = np.abs(arc - s0)
        gap = np.minimum(gap, total - gap)
        flat = max(0.5 * float(length) - float(taper), 0.0)
        ramp = np.clip((gap - flat) / max(float(taper), 1e-6), 0.0, 1.0)
        shape = 0.5 * (1.0 + np.cos(math.pi * ramp))
        out = np.minimum(out, out * (1.0 - shape) + 0.5 * float(width) * shape)
        report.append({'frac': frac, 'length_m': length, 'width_m': width,
                       'arc_m': s0, 'cells': int((shape > 0.5).sum())})
    return out, report


def wall_bulges(center, half, tight, amplitude, periods, seed, pockets=0,
                pocket_depth=0.0, pocket_len=0.0, snake_amp=0.0, snake_wave=0.0):
    n = len(center)
    seg = np.linalg.norm(np.roll(center, -1, axis=0) - center, axis=1)
    arc = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    total = float(arc[-1] + seg[-1])
    rng = np.random.RandomState(int(seed))
    wave = np.zeros(n)
    for k in range(1, int(periods) + 1):
        wave += rng.uniform(0.4, 1.0) * np.sin(2.0 * math.pi * k * arc / total
                                               + rng.uniform(0.0, 2.0 * math.pi))
    wave = wave / max(float(np.abs(wave).max()), 1e-9)
    room = np.clip((np.asarray(half) - tight) / max(float(np.max(half)) - tight, 1e-9),
                   0.0, 1.0)
    snake = np.zeros(n)
    if float(snake_amp) > 0.0 and float(snake_wave) > 0.0:
        snake = float(snake_amp) * np.sin(2.0 * math.pi * arc / float(snake_wave))
    grow = np.zeros(n)
    for _ in range(int(pockets)):
        s0 = rng.uniform(0.0, total)
        width = float(pocket_len) * rng.uniform(0.7, 1.4)
        gap = np.abs(arc - s0)
        gap = np.minimum(gap, total - gap)
        grow = np.maximum(grow, float(pocket_depth) * rng.uniform(0.6, 1.0)
                          * (gap < 0.5 * width).astype(np.float64))
    bend = np.abs(rl.curvature_windowed(center, 0.18))
    bend = rl.smooth_circ(bend / max(float(bend.max()), 1e-9), 41)
    straight = np.clip(1.0 - bend / max(float(bend.max()), 1e-9), 0.0, 1.0)
    return (rl.smooth_circ(snake * straight, 9),
            rl.smooth_circ(float(amplitude) * wave * room, 9),
            rl.smooth_circ(grow * room, 5))


def offset_curve(center, signed):
    _, nrm = rl.compute_normals(center)
    return center + nrm * np.asarray(signed).reshape(-1, 1)


def resample_by_chord(curve, max_step, chord_error):
    k = np.abs(rl.curvature_windowed(curve, 0.12))
    radius = 1.0 / np.maximum(k, 1e-6)
    step = np.minimum(float(max_step), np.sqrt(8.0 * radius * float(chord_error)))
    out = [0]
    i = 0
    n = len(curve)
    while True:
        travelled = 0.0
        j = i
        while travelled < step[i % n] and j - out[-1] < n:
            travelled += float(np.linalg.norm(curve[(j + 1) % n] - curve[j % n]))
            j += 1
        if j >= n:
            break
        out.append(j)
        i = j
    return curve[np.asarray(out) % n]


def wall_boxes(curve, thickness, height, overlap, prefix):
    out = []
    n = len(curve)
    for i in range(n):
        p0 = curve[i]
        p1 = curve[(i + 1) % n]
        d = p1 - p0
        length = float(np.hypot(d[0], d[1]))
        if length < 1e-6:
            continue
        yaw = math.atan2(d[1], d[0])
        mid = 0.5 * (p0 + p1)
        out.append(('%s_%04d' % (prefix, i), float(mid[0]), float(mid[1]),
                    height * 0.5, yaw, length + overlap, thickness, height))
    return out


def rasterize_corridor(centers, radii, wall, resolution, pad):
    hmax = float(np.max(radii))
    lo = centers.min(axis=0) - (hmax + wall + pad)
    hi = centers.max(axis=0) + (hmax + wall + pad)
    origin = (float(math.floor(lo[0] / resolution) * resolution),
              float(math.floor(lo[1] / resolution) * resolution))
    w = int(math.ceil((hi[0] - origin[0]) / resolution)) + 1
    h = int(math.ceil((hi[1] - origin[1]) / resolution)) + 1
    xs = origin[0] + (np.arange(w) + 0.5) * resolution
    ys = origin[1] + (np.arange(h) + 0.5) * resolution
    gx, gy = np.meshgrid(xs, ys)
    best = np.full(gx.shape, 1e9)
    r = np.asarray(radii, dtype=np.float64).reshape(-1)
    for chunk in range(0, len(centers), 256):
        seg = centers[chunk:chunk + 256]
        rs = r[chunk:chunk + 256]
        d = np.sqrt((gx[:, :, None] - seg[:, 0]) ** 2 + (gy[:, :, None] - seg[:, 1]) ** 2)
        best = np.minimum(best, (d - rs).min(axis=2))
    free = best <= 0.0
    band = (best > 0.0) & (best <= float(wall))
    return free, band, origin, resolution


def keep_start_component(free, origin, resolution, start_xy):
    h, w = free.shape
    labels, n = rl.label_components(free)
    px = int(round((start_xy[0] - origin[0]) / resolution - 0.5))
    py = int(round((start_xy[1] - origin[1]) / resolution - 0.5))
    if not (0 <= px < w and 0 <= py < h):
        raise ValueError('the start point falls outside the generated grid')
    tag = int(labels[py, px])
    if tag == 0:
        raise ValueError('the start point is not inside the corridor')
    return labels == tag


def boxes_from_cells(mask, origin, resolution, height, prefix):
    out = []
    h, w = mask.shape
    for row in range(h):
        x = 0
        while x < w:
            if not mask[row, x]:
                x += 1
                continue
            x1 = x
            while x1 + 1 < w and mask[row, x1 + 1]:
                x1 += 1
            cx = origin[0] + (0.5 * (x + x1) + 0.5) * resolution
            cy = origin[1] + (row + 0.5) * resolution
            out.append(('%s_%04d_%04d' % (prefix, row, x), float(cx), float(cy),
                        0.5 * height, 0.0, float((x1 - x + 1) * resolution),
                        float(resolution), float(height)))
            x = x1 + 1
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(
        description='simulation only: build a closed track with one tight corner, '
                    'its occupancy map and the mapping trajectory that seeds the path')
    ap.add_argument('--map-name', default='tight_track')
    ap.add_argument('--world-name', default='tight_track')
    ap.add_argument('--shape', choices=['ellipse', 'hull', 'segments', 'circuit'],
                    default='circuit')
    ap.add_argument('--hairpin-turn', type=float, default=170.0)
    ap.add_argument('--sweep-radius', type=float, default=1.5)
    ap.add_argument('--sweep-turn', type=float, default=95.0)
    ap.add_argument('--back-straight', type=float, default=6.0)
    ap.add_argument('--aspect', type=float, default=2.0)
    ap.add_argument('--tight-radius', type=float, default=0.55)
    ap.add_argument('--wide-radius', type=float, default=0.95)
    ap.add_argument('--centre-distance', type=float, default=3.5)
    ap.add_argument('--corridor-width', type=float, default=0.65)
    ap.add_argument('--corridor-width-wide', type=float, default=None)
    ap.add_argument('--width-smooth-win', type=int, default=41)
    ap.add_argument('--wall-keep', type=float, default=0.05)
    ap.add_argument('--self-ignore', type=float, default=1.0)
    ap.add_argument('--self-window', type=float, default=0.25)
    ap.add_argument('--bulge', type=float, default=0.22)
    ap.add_argument('--bulge-periods', type=int, default=7)
    ap.add_argument('--bulge-seed', type=int, default=7)
    ap.add_argument('--profile-smooth-m', type=float, default=1.0)
    ap.add_argument('--start-clear', type=float, default=1.5)
    ap.add_argument('--snake', type=float, default=0.09)
    ap.add_argument('--snake-wavelength', type=float, default=2.2)
    ap.add_argument('--asym-width', type=float, default=0.3)
    ap.add_argument('--asym-phase-deg', type=float, default=90.0)
    ap.add_argument('--bottleneck', action='append', default=[],
                    metavar='FRAC:LENGTH:WIDTH',
                    help='narrow the corridor to WIDTH m over LENGTH m of arc centred at '
                         'FRAC of the lap; repeatable')
    ap.add_argument('--bottleneck-taper', type=float, default=0.6,
                    help='arc length in m over which a bottleneck opens up again')
    ap.add_argument('--pockets', type=int, default=0)
    ap.add_argument('--pocket-depth', type=float, default=0.3)
    ap.add_argument('--pocket-length', type=float, default=0.5)
    ap.add_argument('--wall-thickness', type=float, default=0.1)
    ap.add_argument('--wall-height', type=float, default=0.5)
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--map-pad', type=float, default=0.35)
    ap.add_argument('--sample-step', type=float, default=0.02)
    ap.add_argument('--wall-step', type=float, default=0.25)
    ap.add_argument('--wall-chord-m', type=float, default=0.005)
    ap.add_argument('--traj-step', type=float, default=0.05)
    ap.add_argument('--spawn-offset', type=float, default=1.0)
    ap.add_argument('--map-dir', default=None)
    ap.add_argument('--world-out', default=None)
    args = ap.parse_args(argv)

    t0 = time.time()
    if args.shape == 'circuit':
        segs = [('a', args.tight_radius, args.hairpin_turn),
                ('s', None),
                ('a', 1.00, -60.0),
                ('s', 1.2),
                ('a', 1.40, 110.0),
                ('s', 2.0),
                ('a', 0.90, -40.0),
                ('s', None),
                ('a', 1.60, 180.0),
                ('s', 1.0)]
        segs[0] = ('a', args.tight_radius, 360.0 - (-60.0 + 110.0 - 40.0 + 180.0))
        base, solved = segment_centerline(segs, args.sample_step)
        print('segments: %s' % ', '.join(
            ('straight %.2f m' % v[1]) if v[0] == 's' else
            ('arc r=%.2f %.0f deg' % (v[1], v[2])) for v in solved))
        i_start = int(0.35 * len(base))
    elif args.shape == 'segments':
        segs = [('a', args.tight_radius, args.hairpin_turn),
                ('s', None),
                ('a', args.sweep_radius, args.sweep_turn),
                ('s', args.back_straight),
                ('a', args.sweep_radius, args.sweep_turn),
                ('s', None)]
        base, solved = segment_centerline(segs, args.sample_step)
        print('segments: %s' % ', '.join(
            ('straight %.2f m' % v[1]) if v[0] == 's' else
            ('arc r=%.2f %.0f deg' % (v[1], v[2])) for v in solved))
        i_start = int(0.5 * len(base))
    elif args.shape == 'ellipse':
        base, ea, eb = ellipse_centerline(args.tight_radius, args.aspect,
                                          args.sample_step)
        i_start = int(0.25 * len(base))
    else:
        base = centerline(args.tight_radius, args.wide_radius, args.centre_distance,
                          args.sample_step)
        phi = math.acos(-(args.wide_radius - args.tight_radius) / args.centre_distance)
        entry = args.tight_radius * np.array([math.cos(-phi), math.sin(-phi)])
        i0 = int(np.argmin(np.hypot(base[:, 0] - entry[0], base[:, 1] - entry[1])))
        straight_len = float(np.linalg.norm(
            (args.centre_distance * np.array([1.0, 0.0]) + args.wide_radius *
             np.array([math.cos(-phi), math.sin(-phi)])) - entry))
        i_start = (i0 + int(0.5 * straight_len / args.sample_step)) % len(base)
    center = rotate_to_start(base, i_start)
    wide = args.corridor_width if args.corridor_width_wide is None \
        else args.corridor_width_wide
    half = half_widths(center, 0.5 * args.corridor_width, 0.5 * wide,
                       args.width_smooth_win, args.wall_thickness,
                       args.wall_keep, args.self_ignore, args.self_window,
                       args.asym_width, math.radians(args.asym_phase_deg))

    map_dir = args.map_dir or os.path.join(RACE, 'maps', args.map_name)
    world_out = args.world_out or os.path.join(HERE, 'generated_tight',
                                               '%s.world' % args.map_name)
    os.makedirs(map_dir, exist_ok=True)
    os.makedirs(os.path.dirname(world_out), exist_ok=True)

    half, necks = apply_bottlenecks(center, half, args.bottleneck, args.bottleneck_taper)
    snake, shift, grow = wall_bulges(center, half, 0.5 * args.corridor_width, args.bulge,
                                     args.bulge_periods, args.bulge_seed, args.pockets,
                                     args.pocket_depth, args.pocket_length,
                                     args.snake, args.snake_wavelength)
    win = arc_window(center, args.profile_smooth_m)
    half = rl.smooth_circ(half, win)
    half, _ = apply_bottlenecks(center, half, args.bottleneck, args.bottleneck_taper)
    shift = rl.smooth_circ(shift, win)
    snake = rl.smooth_circ(snake, win)
    grow = rl.smooth_circ(grow, win)
    taper = start_taper(center, args.start_clear)
    shift = shift * taper
    snake = snake * taper
    bulged = offset_curve(center, shift + snake)
    radii = half + np.abs(shift) + grow
    free_cells, band, origin, res = rasterize_corridor(
        bulged, radii, args.wall_thickness, args.resolution, args.map_pad)
    free_cells = keep_start_component(free_cells, origin, res, (0.0, 0.0))
    band = band & ~free_cells
    rl.save_pgm(os.path.join(map_dir, 'map.pgm'),
                np.where(free_cells, 255, 0).astype(np.uint8)[::-1, :])
    with open(os.path.join(map_dir, 'map.yaml'), 'w') as fh:
        fh.write('image: map.pgm\nmode: trinary\nresolution: %.3f\n'
                 'origin: [%.6f, %.6f, 0]\nnegate: 0\noccupied_thresh: 0.65\n'
                 'free_thresh: 0.196\n' % (res, origin[0], origin[1]))
    traj = rl.resample_closed(center, max(40, int(
        float(np.linalg.norm(np.diff(np.vstack([center, center[0:1]]), axis=0),
                             axis=1).sum()) / args.traj_step)))
    np.save(os.path.join(map_dir, 'map_traj.npy'), traj)
    np.save(os.path.join(map_dir, 'map_traj_odom.npy'),
            traj + np.array([0.0, args.spawn_offset]))

    start = {
        'map_name': args.map_name,
        'created': time.strftime('%Y-%m-%dT%H:%M:%S'),
        'frame': 'map',
        'mapping_start': {'map': [0.0, 0.0, 0.0],
                          'odom': [0.0, float(args.spawn_offset), 0.0]},
        'mapping_end': {'map': [0.0, 0.0, 0.0],
                        'odom': [0.0, float(args.spawn_offset), 0.0]},
        'race_initial': [0.0, 0.0, 0.0],
        'traj_length_m': float(np.linalg.norm(
            np.diff(np.vstack([center, center[0:1]]), axis=0), axis=1).sum()),
        'odom_topic': '/odom',
        'note': 'generated track: map frame is the world frame shifted by the spawn offset',
    }
    with open(os.path.join(map_dir, 'start_pose.yaml'), 'w') as fh:
        yaml.safe_dump(start, fh, sort_keys=False)

    boxes = boxes_from_cells(band, origin, res, args.wall_height, 'wall')
    span = center.max(axis=0) - center.min(axis=0)
    mid = 0.5 * (center.max(axis=0) + center.min(axis=0))
    floor = ('floor', float(mid[0]), float(mid[1] + args.spawn_offset), -0.05, 0.0,
             float(span[0] + 4.0), float(span[1] + 4.0), 0.1)
    parts = [WORLD_HEAD % (args.world_name, '%s_map' % args.map_name)]
    for name, x, y, z, yaw, sx, sy, sz in [floor] + [
            (b[0], b[1], b[2] + args.spawn_offset, b[3], b[4], b[5], b[6], b[7])
            for b in boxes]:
        parts.append(BOX % (name, x, y, z, yaw, sx, sy, sz,
                            name, x, y, z, yaw, sx, sy, sz))
    parts.append(WORLD_TAIL)
    with open(world_out, 'w') as fh:
        fh.write(''.join(parts))

    free, occ, res, origin, _ = rl.load_map(os.path.join(map_dir, 'map.yaml'))
    drivable = rl.drivable_mask(free, occ, res, origin, (0.0, 0.0), log=lambda *a: None)
    field = rl.WallField(drivable, res, origin, max_dist=4.0)
    print('track %s: centreline %.3f m, tight corner radius %.3f m (kappa %.3f 1/m), '
          'corridor %.3f..%.3f m' % (args.map_name, start['traj_length_m'],
                                     args.tight_radius, 1.0 / args.tight_radius,
                                     2.0 * float(half.min()), 2.0 * float(half.max())))
    print('map %dx%d cells at %.3f m, origin (%.3f, %.3f), free %d, occupied %d'
          % (free_cells.shape[1], free_cells.shape[0], res, origin[0], origin[1],
             int(free.sum()), int(occ.sum())))
    print('wall bulge %.3f..%.3f m, snake %.3f m, symmetric pockets up to %.3f m, '
          'corridor %.3f..%.3f m'
          % (float(shift.min()), float(shift.max()), float(np.abs(snake).max()),
             float(grow.max()),
             2.0 * float(radii.min()), 2.0 * float(radii.max())))
    print('world %s: %d wall boxes, clearance on the centreline %.3f..%.3f m'
          % (world_out, len(boxes), float(field.clearance_pts(center).min()),
             float(field.clearance_pts(center).max())))
    for nk in necks:
        print('bottleneck at %.2f of the lap (arc %.2f m): %.2f m wide over %.2f m, %d points'
              % (nk['frac'], nk['arc_m'], nk['width_m'], nk['length_m'], nk['cells']))
    print('written in %.2f s' % (time.time() - t0))
    return 0


if __name__ == '__main__':
    sys.exit(main())
