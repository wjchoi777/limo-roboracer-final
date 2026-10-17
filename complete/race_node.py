#!/usr/bin/env python3
import math
import multiprocessing as mp
import os
import re
import threading
import time

import cv2
import numpy as np
import yaml
from scipy.interpolate import splev, splprep
from scipy.ndimage import distance_transform_edt

import rclpy
import rclpy._rclpy_pybind11
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

_PROC_T0 = time.time()


def load_occupancy(yaml_path):
    with open(yaml_path, 'r') as f:
        meta = yaml.safe_load(f)
    base_dir = os.path.dirname(os.path.abspath(yaml_path))
    image_path = meta['image']
    if not os.path.isabs(image_path):
        image_path = os.path.join(base_dir, image_path)
    img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    resolution = float(meta['resolution'])
    origin = meta['origin']
    negate = int(meta.get('negate', 0))
    mode = meta.get('mode', 'trinary')
    px = img.astype(np.float64) if negate == 0 else (255.0 - img.astype(np.float64))
    if mode == 'trinary':
        free_mask = px >= 250.0
        occ_mask = px <= 10.0
    else:
        occupied_thresh = float(meta.get('occupied_thresh', 0.65))
        free_thresh = float(meta.get('free_thresh', 0.25))
        occ_prob = 1.0 - px / 255.0
        free_mask = occ_prob < free_thresh
        occ_mask = occ_prob > occupied_thresh
    return free_mask, occ_mask, resolution, (float(origin[0]), float(origin[1]))


def rasterize_walls(free_mask, resolution, origin, walls):
    h, w = free_mask.shape
    combined = free_mask.copy()
    for cx, cy, sx, sy in walls:
        x0, y0 = cx - sx / 2, cy - sy / 2
        x1, y1 = cx + sx / 2, cy + sy / 2
        px0, py0 = world_to_pixel(x0, y1, h, resolution, origin)
        px1, py1 = world_to_pixel(x1, y0, h, resolution, origin)
        ix0, ix1 = sorted((int(math.floor(px0)), int(math.ceil(px1))))
        iy0, iy1 = sorted((int(math.floor(py0)), int(math.ceil(py1))))
        ix0, iy0 = max(ix0, 0), max(iy0, 0)
        ix1, iy1 = min(ix1, w - 1), min(iy1, h - 1)
        if ix1 >= ix0 and iy1 >= iy0:
            combined[iy0:iy1 + 1, ix0:ix1 + 1] = False
    return combined


def load_world_walls(world_path):
    text = open(world_path).read()
    blocks = re.findall(
        r'<collision name="wall_\d+">\s*<pose>([^<]+)</pose>\s*<geometry>\s*<box>\s*<size>([^<]+)</size>',
        text,
    )
    walls = []
    for pose, size in blocks:
        vals = [float(v) for v in pose.split()]
        sx, sy, _ = [float(v) for v in size.split()]
        walls.append((vals[0], vals[1], sx, sy))
    return np.array(walls) if walls else np.zeros((0, 4))


def wall_clearance(walls, x, y):
    if len(walls) == 0:
        return 1e9
    cx, cy, sx, sy = walls[:, 0], walls[:, 1], walls[:, 2], walls[:, 3]
    dx = np.maximum(np.abs(x - cx) - sx / 2.0, 0.0)
    dy = np.maximum(np.abs(y - cy) - sy / 2.0, 0.0)
    return float(np.sqrt(dx ** 2 + dy ** 2).min())


def pixel_to_world(px, py, h, resolution, origin):
    wx = origin[0] + px * resolution
    wy = origin[1] + (h - 1 - py) * resolution
    return wx, wy


def world_to_pixel(wx, wy, h, resolution, origin):
    px = (wx - origin[0]) / resolution
    py = (h - 1) - (wy - origin[1]) / resolution
    return px, py


def sample_mask(mask, px, py):
    h, w = mask.shape
    ix = np.clip(np.round(px).astype(np.int64), 0, w - 1)
    iy = np.clip(np.round(py).astype(np.int64), 0, h - 1)
    return mask[iy, ix]


def sample_field(field, px, py):
    h, w = field.shape
    ix = np.clip(np.round(px).astype(np.int64), 0, w - 1)
    iy = np.clip(np.round(py).astype(np.int64), 0, h - 1)
    return field[iy, ix]


def wall_mask(shape, resolution, origin, walls):
    h, w = shape
    m = np.zeros(shape, dtype=bool)
    for cx, cy, sx, sy in walls:
        px0, py0 = world_to_pixel(cx - sx / 2, cy + sy / 2, h, resolution, origin)
        px1, py1 = world_to_pixel(cx + sx / 2, cy - sy / 2, h, resolution, origin)
        ix0, ix1 = sorted((int(math.floor(px0)), int(math.ceil(px1))))
        iy0, iy1 = sorted((int(math.floor(py0)), int(math.ceil(py1))))
        ix0, iy0 = max(ix0, 0), max(iy0, 0)
        ix1, iy1 = min(ix1, w - 1), min(iy1, h - 1)
        if ix1 >= ix0 and iy1 >= iy0:
            m[iy0:iy1 + 1, ix0:ix1 + 1] = True
    return m


def map_wall_offset(occ_mask, resolution, origin, walls, max_shift=1.6):
    if len(walls) == 0 or not occ_mask.any():
        return 0.0, 0.0, 0.0
    wm = wall_mask(occ_mask.shape, resolution, origin, walls)
    if not wm.any():
        return 0.0, 0.0, 0.0
    occ = occ_mask.astype(np.uint8)
    wmu = wm.astype(np.uint8)
    rad = int(round(max_shift / resolution))
    best = (-1, 0, 0)
    for dy in range(-rad, rad + 1):
        rolled = np.roll(occ, dy, axis=0)
        for dx in range(-rad, rad + 1):
            s = int((np.roll(rolled, dx, axis=1) & wmu).sum())
            if s > best[0]:
                best = (s, dx, dy)
    s, dx, dy = best
    base = int((occ & wmu).sum())
    quality = 0.0 if s <= 0 else 1.0 - base / float(s)
    return dx * resolution, -dy * resolution, quality


def align_map_origin(occ_mask, resolution, origin, walls, expect, tol=0.3, log=print):
    ox, oy, quality = map_wall_offset(occ_mask, resolution, origin, walls)
    log(f'map/world correlation offset = ({ox:+.2f}, {oy:+.2f}) m, expected ({expect[0]:+.2f}, {expect[1]:+.2f}) m')
    dev = math.hypot(ox - expect[0], oy - expect[1])
    if dev >= tol:
        log(f'WARNING: alignment offset deviates {dev:.2f} m from the spawn-based expectation '
            f'(tolerance {tol:.2f} m). Mapping may not have started at the default spawn pose.')
    return (origin[0] + ox, origin[1] + oy), (ox, oy), dev


def _free_at(mask, resolution, origin, x, y):
    h, w = mask.shape
    px, py = world_to_pixel(x, y, h, resolution, origin)
    ix, iy = int(round(px)), int(round(py))
    if ix < 0 or iy < 0 or ix >= w or iy >= h:
        return False
    return bool(mask[iy, ix])


def _ray_free_len(mask, resolution, origin, x, y, dx, dy, limit):
    step = resolution * 0.5
    n = int(limit / step)
    t = 0.0
    for i in range(1, n + 1):
        t = i * step
        if not _free_at(mask, resolution, origin, x + dx * t, y + dy * t):
            return t - step
    return t


def snap_to_ridge(mask, resolution, origin, start_xy, radius=1.5):
    h, w = mask.shape
    clear = distance_transform_edt(mask) * resolution
    px, py = world_to_pixel(start_xy[0], start_xy[1], h, resolution, origin)
    rad = int(round(radius / resolution))
    ix0, ix1 = max(int(px) - rad, 0), min(int(px) + rad + 1, w)
    iy0, iy1 = max(int(py) - rad, 0), min(int(py) + rad + 1, h)
    sub = clear[iy0:iy1, ix0:ix1]
    if sub.size == 0 or sub.max() <= 0.0:
        return None
    j, i = np.unravel_index(int(sub.argmax()), sub.shape)
    return pixel_to_world(ix0 + i, iy0 + j, h, resolution, origin)


def fill_small_holes(mask, resolution, walls_px, max_area_m2=1.2):
    holes = (~mask).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(holes, 8)
    h, w = mask.shape
    out = mask.copy()
    max_px = max_area_m2 / (resolution * resolution)
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        if area > max_px:
            continue
        if x == 0 or y == 0 or x + bw >= w or y + bh >= h:
            continue
        sel = lab == i
        if walls_px is not None and bool((sel & walls_px).any()):
            continue
        out[sel] = True
    return out


def corridor_mask(free_mask, resolution, erode_m, start_xy, origin, walls_px=None):
    free_mask = fill_small_holes(free_mask, resolution, walls_px)
    if erode_m <= 0.0:
        er = free_mask
        n, lab = cv2.connectedComponents(er.astype(np.uint8))
        h, w = free_mask.shape
        px, py = world_to_pixel(start_xy[0], start_xy[1], h, resolution, origin)
        ix, iy = int(round(px)), int(round(py))
        li = int(lab[iy, ix]) if (0 <= ix < w and 0 <= iy < h) else 0
        if li == 0:
            sizes = [(lab == i).sum() for i in range(1, n)]
            if not sizes:
                return free_mask
            li = 1 + int(np.argmax(sizes))
        return lab == li
    r = max(1, int(round(erode_m / resolution)))
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    er = cv2.erode(free_mask.astype(np.uint8), k) > 0
    if not er.any():
        return free_mask
    n, lab = cv2.connectedComponents(er.astype(np.uint8))
    h, w = free_mask.shape
    px, py = world_to_pixel(start_xy[0], start_xy[1], h, resolution, origin)
    ix, iy = int(round(px)), int(round(py))
    li = 0
    if 0 <= ix < w and 0 <= iy < h:
        li = int(lab[iy, ix])
    if li == 0:
        sizes = [(lab == i).sum() for i in range(1, n)]
        if not sizes:
            return free_mask
        li = 1 + int(np.argmax(sizes))
    return lab == li


def trace_centerline_ridge(free_mask, resolution, origin, start_xy, start_yaw,
                           step=0.12, lateral_limit=2.5, max_steps=3000,
                           close_radius=1.0, min_length=15.0, erode_m=0.20,
                           max_turn=0.30, walls_px=None, log=print):
    mask = corridor_mask(free_mask, resolution, erode_m, start_xy, origin, walls_px)
    start = snap_to_ridge(mask, resolution, origin, start_xy)
    if start is None:
        mask = free_mask
        start = snap_to_ridge(mask, resolution, origin, start_xy)
    if start is None:
        log('ridge seed: start pose is not in free space')
        return None
    p = np.array(start, dtype=np.float64)
    d = np.array([math.cos(start_yaw), math.sin(start_yaw)], dtype=np.float64)
    d0 = d.copy()
    pts = [p.copy()]
    travelled = 0.0
    left_start = False
    best_back = (1e9, -1)

    def finish(reason):
        bd, bi = best_back
        if bi > 20 and bd < 2.5:
            log(f'ridge seed: {reason}, closing at nearest return ({bd:.2f} m)')
            return np.array(pts[:bi + 1])
        log(f'ridge seed: {reason} after {travelled:.1f} m')
        return None

    for _ in range(max_steps):
        nxt = p + d * step
        if not _free_at(mask, resolution, origin, nxt[0], nxt[1]):
            turned = False
            for ang in (0.12, -0.12, 0.25, -0.25, 0.4, -0.4, 0.6, -0.6, 0.9, -0.9):
                c, s = math.cos(ang), math.sin(ang)
                dd = np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])
                cand = p + dd * step
                if _free_at(mask, resolution, origin, cand[0], cand[1]):
                    d, nxt, turned = dd, cand, True
                    break
            if not turned:
                return finish('dead end')
        n = np.array([-d[1], d[0]])
        ll = _ray_free_len(mask, resolution, origin, nxt[0], nxt[1], n[0], n[1], lateral_limit)
        rr = _ray_free_len(mask, resolution, origin, nxt[0], nxt[1], -n[0], -n[1], lateral_limit)
        if ll + rr < lateral_limit * 1.9:
            shift = max(-0.4, min(0.4, 0.5 * (ll - rr)))
            cand = nxt + n * shift
            if _free_at(mask, resolution, origin, cand[0], cand[1]):
                nxt = cand
        mv = nxt - p
        nrm = float(np.hypot(mv[0], mv[1]))
        if nrm > 1e-6:
            nd = mv / nrm
            ang = math.atan2(d[0] * nd[1] - d[1] * nd[0], float(np.dot(d, nd)))
            ang = max(-max_turn, min(max_turn, ang))
            c, sn = math.cos(ang), math.sin(ang)
            d = np.array([c * d[0] - sn * d[1], sn * d[0] + c * d[1]])
            d /= max(float(np.hypot(d[0], d[1])), 1e-9)
        travelled += nrm
        p = nxt
        pts.append(p.copy())
        dist0 = float(np.hypot(p[0] - start[0], p[1] - start[1]))
        if not left_start and dist0 > 2.0 * close_radius:
            left_start = True
        if left_start and travelled > min_length and float(np.dot(d, d0)) > 0.3:
            if dist0 < best_back[0]:
                best_back = (dist0, len(pts) - 1)
            if dist0 < close_radius:
                out = np.array(pts)
                log(f'ridge seed: closed loop, {len(out)} points, {travelled:.2f} m')
                return out
    return finish('did not close')


DEFAULT_LAP_ODOM = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'lap_odom.npy')


def odom_seed(path, free_mask, resolution, origin, walls=None, check_origin=None, log=print):
    if not path or not os.path.isfile(path):
        log(f'odom seed: no lap recording at {path}')
        return None
    try:
        pts = np.load(path)
    except Exception as exc:
        log(f'odom seed: cannot read {path}: {exc}')
        return None
    pts = np.asarray(pts, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 20:
        log(f'odom seed: unusable recording, shape {pts.shape}')
        return None
    keep = [0]
    for i in range(1, len(pts)):
        if float(np.hypot(*(pts[i] - pts[keep[-1]]))) >= 0.02:
            keep.append(i)
    if len(keep) < len(pts):
        log(f'odom seed: dropped {len(pts) - len(keep)} duplicate/stationary points')
    pts = pts[keep]
    if len(pts) < 20:
        log('odom seed: too few distinct points')
        return None
    step = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(step)])
    back = np.hypot(pts[:, 0] - pts[0, 0], pts[:, 1] - pts[0, 1])
    left = np.where(cum > 10.0)[0]
    if len(left):
        near = left[back[left] < 1.5]
        if len(near):
            cut = int(near[0])
            if cum[-1] > 1.3 * cum[cut] and cut > 20:
                log(f'odom seed: more than one lap, truncating at {cum[cut]:.2f} m '
                    f'(recording was {cum[-1]:.2f} m)')
                pts = pts[:cut + 1]
    length = float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())
    gap = float(np.hypot(*(pts[-1] - pts[0])))
    if length < 10.0:
        log(f'odom seed: lap too short ({length:.2f} m)')
        return None
    if gap > 3.0:
        log(f'odom seed: lap not closed, start/end {gap:.2f} m apart')
        return None
    co = check_origin if check_origin is not None else origin
    inside = sum(1 for x, y in pts if _free_at(free_mask, resolution, co, x, y))
    frac = inside / float(len(pts))
    if walls is not None and len(walls) > 0:
        clear = np.array([wall_clearance(walls, x, y) for x, y in pts])
        on_track = float((clear > 0.02).mean())
        log(f'odom seed: {len(pts)} points, {length:.2f} m, closure gap {gap:.2f} m, '
            f'{100.0 * on_track:.0f}% clear of world walls, '
            f'{100.0 * frac:.0f}% inside the mapped corridor')
        if on_track < 0.5:
            log('odom seed: recording is not on the track, rejected')
            return None
    else:
        log(f'odom seed: {len(pts)} points, {length:.2f} m, closure gap {gap:.2f} m, '
            f'{100.0 * frac:.0f}% inside the mapped corridor')
        if frac < 0.5:
            log('odom seed: recording does not match the map, rejected')
            return None
    return pts


def smooth_polyline_circ(pts, win):
    win = int(win)
    if win < 3 or len(pts) < win * 2:
        return pts
    if win % 2 == 0:
        win += 1
    half = win // 2
    ext = np.concatenate([pts[-half:], pts, pts[:half]], axis=0)
    ker = np.ones(win) / float(win)
    sx = np.convolve(ext[:, 0], ker, mode='valid')
    sy = np.convolve(ext[:, 1], ker, mode='valid')
    return np.stack([sx, sy], axis=1)


def smooth_seed(pts, n_out, win, log=print):
    uni = resample_closed_curve(pts, n_out, smooth_factor=0.0)
    before = float(np.abs(path_curvature(uni)[0]).max())
    if int(win) >= 3:
        uni = smooth_polyline_circ(uni, win)
        uni = resample_closed_curve(uni, n_out, smooth_factor=0.0)
    after = float(np.abs(path_curvature(uni)[0]).max())
    log(f'odom seed smoothing window {int(win)}: seed max |kappa| {before:.2f} -> {after:.2f}')
    return uni


def ridge_seed(free_mask, resolution, origin, start_xy, start_yaw, walls_px=None, log=print):
    best = None
    for erode_m in (0.22, 0.16, 0.10, 0.04, 0.0):
        got = trace_centerline_ridge(free_mask, resolution, origin, start_xy, start_yaw,
                                     erode_m=erode_m, walls_px=walls_px, log=lambda m: None)
        if got is None:
            continue
        length = float(np.linalg.norm(np.diff(got, axis=0), axis=1).sum())
        log(f'ridge seed: erode {erode_m:.2f} m closed at {length:.2f} m, {len(got)} points')
        if best is None or length < best[0]:
            best = (length, got)
    if best is None:
        log('ridge seed: no erosion level produced a closed loop')
        return None
    log(f'ridge seed: using loop of {best[0]:.2f} m')
    return best[1]


def extract_centerline(free_mask, resolution, origin, n_angles=360):
    h, w = free_mask.shape
    clearance_px = distance_transform_edt(free_mask)
    ys, xs = np.nonzero(free_mask)
    cx_px = xs.mean()
    cy_px = ys.mean()
    max_r = math.hypot(w, h) * resolution
    step = resolution * 0.5
    n_steps = int(max_r / step)
    r = (np.arange(1, n_steps + 1) * step)
    points = []
    for i in range(n_angles):
        theta = 2.0 * math.pi * i / n_angles
        px = cx_px + (r / resolution) * math.cos(theta)
        py = cy_px + (r / resolution) * (-math.sin(theta))
        inside = (px >= 0) & (px < w) & (py >= 0) & (py < h)
        if not np.any(inside):
            continue
        free_hits = np.zeros(len(r), dtype=bool)
        free_hits[inside] = sample_mask(free_mask, px[inside], py[inside])
        clear_vals = np.zeros(len(r), dtype=np.float64)
        clear_vals[inside] = sample_field(clearance_px, px[inside], py[inside])

        best_peak = -1.0
        best_peak_idx = -1
        k = 0
        n = len(r)
        while k < n:
            if free_hits[k]:
                j = k
                while j < n and free_hits[j]:
                    j += 1
                seg = clear_vals[k:j]
                peak = seg.max()
                if peak > best_peak:
                    best_peak = peak
                    best_peak_idx = k + int(seg.argmax())
                k = j
            else:
                k += 1
        if best_peak_idx < 0:
            continue
        wx, wy = pixel_to_world(px[best_peak_idx], py[best_peak_idx], h, resolution, origin)
        points.append((theta, wx, wy))

    points.sort(key=lambda t: t[0])
    pts = np.array([[p[1], p[2]] for p in points])
    return pts


def project_clear(pts, free_mask, resolution, origin, search_radius=1.2):
    h, w = free_mask.shape
    out = pts.copy()
    ys_free, xs_free = np.nonzero(free_mask)
    free_wx = origin[0] + xs_free * resolution
    free_wy = origin[1] + (h - 1 - ys_free) * resolution
    for i in range(len(pts)):
        x, y = pts[i]
        px, py = world_to_pixel(x, y, h, resolution, origin)
        ix, iy = int(round(px)), int(round(py))
        ok = 0 <= ix < w and 0 <= iy < h and free_mask[iy, ix]
        if ok:
            continue
        d2 = (free_wx - x) ** 2 + (free_wy - y) ** 2
        j = int(np.argmin(d2))
        out[i] = (free_wx[j], free_wy[j])
    return out


def resample_closed_curve(pts, n_out, smooth_factor):
    pts_ext = np.vstack([pts, pts[0:1]])
    tck, u = splprep([pts_ext[:, 0], pts_ext[:, 1]], per=1, s=smooth_factor)
    u_fine = np.linspace(0, 1, 2000, endpoint=False)
    xf, yf = splev(u_fine, tck)
    xf = np.asarray(xf)
    yf = np.asarray(yf)
    seg = np.hypot(np.diff(xf, append=xf[0]), np.diff(yf, append=yf[0]))
    s = np.concatenate([[0.0], np.cumsum(seg)])[:-1]
    total = s[-1] + seg[-1]
    s_target = np.linspace(0, total, n_out, endpoint=False)
    x_out = np.interp(s_target, s, xf, period=total)
    y_out = np.interp(s_target, s, yf, period=total)
    return np.stack([x_out, y_out], axis=1)


def compute_normals(pts):
    nxt = np.roll(pts, -1, axis=0)
    prv = np.roll(pts, 1, axis=0)
    tangent = nxt - prv
    norm = np.linalg.norm(tangent, axis=1, keepdims=True)
    norm[norm < 1e-9] = 1e-9
    tangent = tangent / norm
    normal = np.stack([-tangent[:, 1], tangent[:, 0]], axis=1)
    return tangent, normal


def ray_clearance(free_mask, resolution, origin, origin_xy, direction_xy, max_dist):
    h, w = free_mask.shape
    step = resolution * 0.5
    n_steps = max(1, int(max_dist / step))
    d = np.arange(1, n_steps + 1) * step
    wx = origin_xy[0] + direction_xy[0] * d
    wy = origin_xy[1] + direction_xy[1] * d
    px, py = world_to_pixel(wx, wy, h, resolution, origin)
    inside = (px >= 0) & (px < w) & (py >= 0) & (py < h)
    if not np.any(inside):
        return 0.0
    occ = ~sample_mask(free_mask, px, py)
    hit_idx = np.where(occ & inside)[0]
    first_outside = np.where(~inside)[0]
    limit = hit_idx[0] if len(hit_idx) > 0 else n_steps
    if len(first_outside) > 0:
        limit = min(limit, first_outside[0])
    return d[limit - 1] if limit > 0 else 0.0


def compute_track_bounds(pts, normals, free_mask, resolution, origin, max_width=3.0):
    left = np.zeros(len(pts))
    right = np.zeros(len(pts))
    for i in range(len(pts)):
        left[i] = ray_clearance(free_mask, resolution, origin, pts[i], normals[i], max_width)
        right[i] = ray_clearance(free_mask, resolution, origin, pts[i], -normals[i], max_width)
    return left, right


def optimize_raceline(pts, normals, left_bound, right_bound, margin, iterations, step_size):
    n = len(pts)
    offset = np.zeros(n)
    lo = np.minimum(0.0, -(right_bound - margin))
    hi = np.maximum(0.0, left_bound - margin)
    for _ in range(iterations):
        cur = pts + normals * offset[:, None]
        prv = np.roll(cur, 1, axis=0)
        nxt = np.roll(cur, -1, axis=0)
        lap = 0.5 * (prv + nxt) - cur
        delta = np.einsum('ij,ij->i', lap, normals)
        offset = offset + step_size * delta
        offset = np.clip(offset, lo, hi)
    final_pts = pts + normals * offset[:, None]
    return final_pts


def path_curvature(pts):
    nxt = np.roll(pts, -1, axis=0)
    prv = np.roll(pts, 1, axis=0)
    ds_next = np.linalg.norm(nxt - pts, axis=1)
    ds_prev = np.linalg.norm(pts - prv, axis=1)
    heading = np.arctan2(nxt[:, 1] - pts[:, 1], nxt[:, 0] - pts[:, 0])
    heading_prev = np.arctan2(pts[:, 1] - prv[:, 1], pts[:, 0] - prv[:, 0])
    dtheta = np.arctan2(np.sin(heading - heading_prev), np.cos(heading - heading_prev))
    ds = 0.5 * (ds_next + ds_prev)
    ds[ds < 1e-6] = 1e-6
    kappa = dtheta / ds
    return kappa, ds, heading


def velocity_profile(kappa, ds, v_max, a_lat_max, a_long_max, v_floor, yaw_rate_max):
    kappa_abs = np.abs(kappa) + 1e-6
    v_curve = np.sqrt(a_lat_max / kappa_abs)
    v_yaw = yaw_rate_max / kappa_abs
    v = np.minimum(np.minimum(v_curve, v_yaw), v_max)
    n = len(v)
    for _ in range(4):
        for i in range(n):
            ip = (i - 1) % n
            v[i] = min(v[i], math.sqrt(v[ip] ** 2 + 2.0 * a_long_max * ds[i]))
    for _ in range(4):
        for i in range(n - 1, -1, -1):
            inx = (i + 1) % n
            v[i] = min(v[i], math.sqrt(v[inx] ** 2 + 2.0 * a_long_max * ds[i]))
    v = np.maximum(v, v_floor)
    return v


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def near_walls(walls, center, k):
    d = np.hypot(center[:, 0:1] - walls[None, :, 0], center[:, 1:2] - walls[None, :, 1])
    return np.argsort(d, axis=1)[:, :min(k, len(walls))]


def local_clear(walls, nidx, pts):
    w = walls[nidx]
    dx = np.maximum(np.abs(pts[:, 0:1] - w[:, :, 0]) - w[:, :, 2] / 2.0, 0.0)
    dy = np.maximum(np.abs(pts[:, 1:2] - w[:, :, 1]) - w[:, :, 3] / 2.0, 0.0)
    return np.sqrt(dx ** 2 + dy ** 2).min(axis=1)


def project_offsets(center, nrm, walls, nidx, off, need):
    lo = np.zeros_like(off)
    hi = off.copy()
    ok = local_clear(walls, nidx, center + nrm * hi[:, None]) >= need
    for _ in range(14):
        mid = 0.5 * (lo + hi)
        good = local_clear(walls, nidx, center + nrm * mid[:, None]) >= need
        lo = np.where(good, mid, lo)
        hi = np.where(good, hi, mid)
    return np.where(ok, off, lo)


def smooth_circ(off, w):
    k = np.ones(w) / w
    pad = np.concatenate([off[-(w // 2):], off, off[:w // 2]])
    return np.convolve(pad, k, mode='valid')


def optimize_smooth(center, nrm, walls, margin, iters, step, buffer=0.05, rounds=40, win=9, k=60,
                    floor=0.0):
    nidx = near_walls(walls, center, k)
    base = local_clear(walls, nidx, center)
    if floor > 0.0:
        base = np.maximum(base, floor)
    need = np.minimum(margin, base)
    need_b = np.minimum(margin + buffer, base)
    off = np.zeros(len(center))
    for _ in range(iters):
        cur = center + nrm * off[:, None]
        lap = 0.5 * (np.roll(cur, 1, axis=0) + np.roll(cur, -1, axis=0)) - cur
        off = project_offsets(center, nrm, walls, nidx, off + step * np.einsum('ij,ij->i', lap, nrm), need_b)
    for _ in range(rounds):
        off = project_offsets(center, nrm, walls, nidx, smooth_circ(off, win), need_b)
    off = smooth_circ(off, win)
    off = project_offsets(center, nrm, walls, nidx, off, need)
    return center + nrm * off[:, None]


def exact_clear(walls, pts):
    if len(walls) == 0 or len(pts) == 0:
        return np.full(len(pts), 1e9)
    dx = np.maximum(np.abs(pts[:, 0:1] - walls[None, :, 0]) - walls[None, :, 2] / 2.0, 0.0)
    dy = np.maximum(np.abs(pts[:, 1:2] - walls[None, :, 1]) - walls[None, :, 3] / 2.0, 0.0)
    return np.sqrt(dx ** 2 + dy ** 2).min(axis=1)


def cap_curvature(pts, walls, margin, cap, rounds, n_out, floor=0.24, allow=0.06, log=print):
    if cap <= 0.0 or rounds <= 0 or len(walls) == 0:
        return pts
    p = pts.copy()
    n = len(p)
    k0, _, _ = path_curvature(p)
    n_before = int((np.abs(k0) > cap).sum())
    max_before = float(np.abs(k0).max())
    if n_before == 0:
        return pts
    clr0 = np.array([wall_clearance(walls, x, y) for x, y in p])
    lim = np.maximum(clr0 - float(allow), float(floor))
    lim = np.minimum(lim, clr0)
    best_p = p.copy()
    best_key = (max_before, n_before)
    for win in (2, 4, 6, 10, 16):
        for _ in range(int(rounds)):
            k, _, _ = path_curvature(p)
            over = int((np.abs(k) > cap).sum())
            key = (float(np.abs(k).max()), over)
            if key < best_key:
                best_key, best_p = key, p.copy()
            if over == 0:
                break
            w = np.zeros(n)
            bi = np.where(np.abs(k) > cap)[0]
            for d in range(-win, win + 1):
                t = 1.0 - abs(d) / float(win + 1)
                idx = (bi + d) % n
                w[idx] = np.maximum(w[idx], t)
            sm = 0.5 * (np.roll(p, 1, axis=0) + np.roll(p, -1, axis=0))
            cand = p + (0.5 * w)[:, None] * (sm - p)
            cc = np.array([wall_clearance(walls, x, y) for x, y in cand])
            rej = cc < lim
            cand[rej] = p[rej]
            if np.allclose(cand, p):
                break
            p = cand
        if best_key[1] == 0:
            break
    p = best_p
    k, _, _ = path_curvature(p)
    n_after = int((np.abs(k) > cap).sum())
    max_after = float(np.abs(k).max())
    if max_after > max_before * 1.001:
        log(f'curvature cap {cap:.2f}: no improvement '
            f'({n_before} pts / {max_before:.2f} -> {n_after} pts / {max_after:.2f}), keeping original path')
        return pts
    log(f'curvature cap {cap:.2f}: over-limit points {n_before} -> {n_after}, max |kappa| {max_after:.3f}')
    return p


def exact_bounds(pts, normals, walls, max_d=2.0, step=0.02, hit=0.02):
    n = len(pts)
    left = np.full(n, max_d)
    right = np.full(n, max_d)
    if len(walls) == 0:
        return left, right
    done_l = np.zeros(n, dtype=bool)
    done_r = np.zeros(n, dtype=bool)
    cx, cy, sx, sy = walls[:, 0], walls[:, 1], walls[:, 2], walls[:, 3]

    def clr(p):
        dx = np.maximum(np.abs(p[:, 0:1] - cx[None, :]) - sx[None, :] / 2.0, 0.0)
        dy = np.maximum(np.abs(p[:, 1:2] - cy[None, :]) - sy[None, :] / 2.0, 0.0)
        return np.sqrt(dx ** 2 + dy ** 2).min(axis=1)

    for d in np.arange(0.0, max_d, step):
        hl = (clr(pts + normals * d) < hit) & ~done_l
        left[hl] = d
        done_l |= hl
        hr = (clr(pts - normals * d) < hit) & ~done_r
        right[hr] = d
        done_r |= hr
        if done_l.all() and done_r.all():
            break
    return left, right


def avoid_offsets(obs, path_xy, normals, left_b, right_b, start_idx, n_back, n_ahead,
                  need, wall_margin, half_width, ramp_in, ramp_out, prev_full, gap_pts,
                  lat_pts=1, slack_min=0.0, need_max=None, slack_ref=0.0,
                  speed_min=1.0, speed_max=1.0, need_reserve=0.05, detect_pad=0.1,
                  narrow_pad=0.0, narrow_speed=1.0, narrow_pts=0, ramp_in_narrow=0,
                  narrow_gate=0.25, hold_pts=0, tight_slack=0.0):
    n = len(path_xy)
    idxs = (start_idx + np.arange(-n_back, n_ahead)) % n
    off = np.zeros(len(idxs))
    cap = np.full(len(idxs), speed_max)
    info = []
    if len(obs) == 0:
        return idxs, off, info, cap
    win = path_xy[idxs]
    nrm = normals[idxs]
    d2 = ((obs[:, None, :] - win[None, :, :]) ** 2).sum(axis=2)
    j = np.argmin(d2, axis=1)
    dist = np.sqrt(d2[np.arange(len(obs)), j])
    lat = ((obs - win[j]) * nrm[j]).sum(axis=1)
    blk = (np.abs(lat) < need + detect_pad) & (dist < need + detect_pad) & (j > 0) & (j < len(idxs) - 1)
    if not np.any(blk):
        return idxs, off, info, cap
    order = np.argsort(j[blk])
    jb_all = j[blk][order]
    lat_all = lat[blk][order]
    cuts = np.where(np.diff(jb_all) > gap_pts)[0] + 1
    k = np.arange(len(idxs))
    for jj, ll in zip(np.split(jb_all, cuts), np.split(lat_all, cuts)):
        ja, jb = int(jj.min()), int(jj.max())
        ll = lat[(j >= ja - lat_pts) & (j <= jb + lat_pts) & (np.abs(lat) < 2.0)]
        seg = idxs[ja:jb + 1]
        room_l = float(left_b[seg].min()) - half_width - wall_margin
        room_r = float(right_b[seg].min()) - half_width - wall_margin
        prev = float(prev_full[seg].mean())
        w = np.zeros(len(idxs))
        w[(k >= ja) & (k <= jb)] = 1.0
        m_in = (k < ja) & (k > ja - ramp_in)
        w[m_in] = 0.5 - 0.5 * np.cos(np.pi * (k[m_in] - (ja - ramp_in)) / ramp_in)
        m_out = (k > jb) & (k < jb + ramp_out)
        w[m_out] = 0.5 + 0.5 * np.cos(np.pi * (k[m_out] - jb) / ramp_out)
        act = w > 0.05
        rroom_l = float(np.min((left_b[idxs[act]] - half_width - wall_margin) / w[act]))
        rroom_r = float(np.min((right_b[idxs[act]] - half_width - wall_margin) / w[act]))
        lo_lat, hi_lat = float(ll.min()), float(ll.max())
        use_need = need
        if need_max is not None and need_max > need:
            best_need = need
            steps = np.linspace(need_max, need, 7)
            for cand in steps:
                sl = rroom_l - (hi_lat + cand)
                sr = rroom_r + (lo_lat - cand)
                if max(sl, sr) >= need_reserve:
                    best_need = float(cand)
                    break
            use_need = max(best_need, need) if best_need >= need else need
        o_l = hi_lat + use_need
        o_r = lo_lat - use_need
        ok_l = o_l <= room_l
        ok_r = -o_r <= room_r
        slack_l = rroom_l - o_l
        slack_r = rroom_r + o_r
        wl_c = float(left_b[seg].min())
        wr_c = float(right_b[seg].min())
        cen_l = 0.5 * (hi_lat + wl_c)
        cen_r = 0.5 * (lo_lat - wr_c)
        if tight_slack > 0.0 and slack_l < tight_slack and slack_r < tight_slack:
            o = cen_l if abs(cen_l) <= abs(cen_r) else cen_r
        elif ok_l and ok_r:
            if abs(prev) > 0.05:
                o = o_l if prev > 0 else o_r
                sl_pick = slack_l if prev > 0 else slack_r
            else:
                if slack_l >= slack_r:
                    o, sl_pick = o_l, slack_l
                else:
                    o, sl_pick = o_r, slack_r
            if need_reserve > 0.0 and sl_pick < need_reserve:
                o = min(o, cen_l) if o > 0 else max(o, cen_r)
        elif ok_l:
            o = o_l
            if need_reserve > 0.0 and slack_l < need_reserve:
                o = min(o, cen_l)
        elif ok_r:
            o = o_r
            if need_reserve > 0.0 and slack_r < need_reserve:
                o = max(o, cen_r)
        else:
            c_l, c_r = cen_l, cen_r
            gap_l = wl_c - hi_lat
            gap_r = wr_c + lo_lat
            if abs(prev) > 0.05:
                o = c_l if prev > 0 else c_r
            else:
                o = c_l if gap_l >= gap_r else c_r
        if slack_min > 0.0:
            hi = max(rroom_l - slack_min, 0.0)
            lo = -max(rroom_r - slack_min, 0.0)
            oc = min(max(o, lo), hi)
            if oc != o:
                dbg_clamp = (o, oc)
                o = oc
            else:
                dbg_clamp = None
        else:
            dbg_clamp = None
        v = w * o
        rep = np.abs(v) > np.abs(off)
        off[rep] = v[rep]
        if slack_ref > 0.0 and speed_min < speed_max:
            sl_use = slack_l if o > 0 else slack_r
            f = min(max(sl_use / slack_ref, 0.0), 1.0)
            seg_cap = speed_min + (speed_max - speed_min) * f
            cap[act] = np.minimum(cap[act], seg_cap)
        side_gap = (wl_c - hi_lat) if o > 0 else (wr_c + lo_lat)
        is_narrow = side_gap < 2.0 * half_width + narrow_gate
        jb_h = jb
        if hold_pts > 0 and abs(o) > 1e-6:
            for t in range(jb + 1, min(jb + hold_pts, len(idxs) - 1) + 1):
                room_t = float(left_b[idxs[t]]) if o > 0 else float(right_b[idxs[t]])
                if room_t - half_width - wall_margin < abs(o):
                    break
                jb_h = t
        if jb_h > jb:
            w = np.zeros(len(idxs))
            w[(k >= ja) & (k <= jb_h)] = 1.0
            r_in = ramp_in_narrow if (ramp_in_narrow > ramp_in and is_narrow) else ramp_in
            m_in3 = (k < ja) & (k > ja - r_in)
            w[m_in3] = 0.5 - 0.5 * np.cos(np.pi * (k[m_in3] - (ja - r_in)) / r_in)
            m_out3 = (k > jb_h) & (k < jb_h + ramp_out)
            w[m_out3] = 0.5 + 0.5 * np.cos(np.pi * (k[m_out3] - jb_h) / ramp_out)
            act = w > 0.05
        if narrow_pad > 0.0 and narrow_speed < speed_max and is_narrow:
            a = max(ja - narrow_pts, 0)
            b = min(jb + narrow_pts, len(idxs) - 1)
            cap[a:b + 1] = np.minimum(cap[a:b + 1], narrow_speed)
        if ramp_in_narrow > ramp_in and is_narrow and jb_h == jb:
            w = np.zeros(len(idxs))
            w[(k >= ja) & (k <= jb)] = 1.0
            m_in2 = (k < ja) & (k > ja - ramp_in_narrow)
            w[m_in2] = 0.5 - 0.5 * np.cos(np.pi * (k[m_in2] - (ja - ramp_in_narrow)) / ramp_in_narrow)
            m_out2 = (k > jb) & (k < jb + ramp_out)
            w[m_out2] = 0.5 + 0.5 * np.cos(np.pi * (k[m_out2] - jb) / ramp_out)
        info.append((int(idxs[ja]), int(idxs[jb]), o, ok_l or ok_r,
                     dict(room_l=room_l, room_r=room_r, rroom_l=rroom_l, rroom_r=rroom_r,
                          o_l=o_l, o_r=o_r, ok_l=bool(ok_l), ok_r=bool(ok_r),
                          slack_l=slack_l, slack_r=slack_r, prev=prev, clamp=dbg_clamp,
                          need=use_need,
                          lat_min=float(ll.min()), lat_max=float(ll.max()))))
    return idxs, off, info, cap


BODY_X, BODY_Y = 0.19, 0.31


def body_outline(x, y, yaw, n=12):
    hx, hy = BODY_X / 2.0, BODY_Y / 2.0
    c, sn = math.cos(yaw), math.sin(yaw)
    e = []
    for t in np.linspace(-hx, hx, n):
        e += [(t, -hy), (t, hy)]
    for t in np.linspace(-hy, hy, n):
        e += [(-hx, t), (hx, t)]
    p = np.array(e)
    return np.stack([x + c * p[:, 0] - sn * p[:, 1], y + sn * p[:, 0] + c * p[:, 1]], axis=1)


def _box_outline(cx, cy, sx, sy, n=12):
    hx, hy = sx / 2.0, sy / 2.0
    e = []
    for t in np.linspace(-hx, hx, n):
        e += [(cx + t, cy - hy), (cx + t, cy + hy)]
    for t in np.linspace(-hy, hy, n):
        e += [(cx - hx, cy + t), (cx + hx, cy + t)]
    return np.array(e)


def _poly_box_dist(poly, box):
    cx, cy, sx, sy = box
    dx = np.maximum(np.abs(poly[:, 0] - cx) - sx / 2.0, 0.0)
    dy = np.maximum(np.abs(poly[:, 1] - cy) - sy / 2.0, 0.0)
    d1 = float(np.sqrt(dx ** 2 + dy ** 2).min())
    bo = _box_outline(cx, cy, sx, sy)
    d2 = float(np.sqrt(((bo[:, None, :] - poly[None, :, :]) ** 2).sum(axis=2)).min())
    return min(d1, d2)


def body_clearances(pts, headings, walls):
    if len(walls) == 0:
        return np.full(len(pts), 9.0)
    out = np.empty(len(pts))
    for i in range(len(pts)):
        poly = body_outline(pts[i, 0], pts[i, 1], headings[i])
        near = np.where(np.hypot(walls[:, 0] - pts[i, 0], walls[:, 1] - pts[i, 1]) < 1.8)[0]
        out[i] = min((_poly_box_dist(poly, walls[j]) for j in near), default=9.0)
    return out


def score_candidate(pts, headings, kappa, ds, speed, walls, cap, normals=None):
    bc = body_clearances(pts, headings, walls)
    est = float((ds / np.maximum(speed, 1e-3)).sum())
    off_c = 0.0
    if normals is not None and len(walls) > 0:
        lb, rb = exact_bounds(pts, normals, walls)
        off_c = float(np.abs(0.5 * (np.asarray(lb) - np.asarray(rb))).mean())
    return {
        'minclr': float(bc.min()),
        'n_lt08': int((bc < 0.08).sum()),
        'maxk': float(np.abs(kappa).max()),
        'n_overk': int((np.abs(kappa) > cap).sum()),
        'length': float(ds.sum()),
        'est': est,
        'offc': off_c,
        'pathclr': float(min(wall_clearance(walls, x, y) for x, y in pts)) if len(walls) else 9.0,
    }


def candidate_fails(sc):
    out = []
    if not (41.0 <= sc['length'] <= 46.0):
        out.append(f"length {sc['length']:.2f} m outside 41-46 m")
    steer_cap = math.tan(0.42) / 0.24
    if sc['maxk'] > steer_cap:
        out.append(f"max |kappa| {sc['maxk']:.2f} over the steering limit {steer_cap:.2f}")
    if sc['minclr'] < 0.07:
        out.append(f"body clearance {sc['minclr']:.4f} m under 0.07 m")
    if sc.get('pathclr', 9.0) < 0.15:
        out.append(f"path wall clearance {sc['pathclr']:.3f} m under 0.15 m")
    return out


def candidate_rank(sc, w_center=0.0):
    bad_k = 1 if sc['maxk'] > 8.0 else 0
    return (bad_k, -min(sc['minclr'], 0.12), w_center * sc.get('offc', 0.0),
            min(sc['maxk'], 8.0) / 8.0 * 0.02, sc['est'] * 0.001)


PATH_PARAM_KEYS = (
    'map_yaml', 'world_file', 'vehicle_half_width', 'safety_margin', 'max_speed',
    'a_lat_max', 'a_long_max', 'v_floor', 'yaw_rate_max', 'path_points',
    'smoothing_iterations', 'smoothing_step', 'recenter_rounds', 'recenter_smooth',
    'race_margin', 'race_iters', 'seed_mode', 'map_align', 'start_x', 'start_y',
    'lap_odom', 'kappa_cap', 'kappa_rounds', 'seed_smooth', 'kappa_floor', 'kappa_allow',
    'clear_floor', 'parallel', 'center_weight', 'candidates2',
    'candidates',
)

DEFAULT_GLOBAL_PATH_NPZ = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'global_path.npz')


def _build_one(seed_pts, combined_mask, resolution, origin, walls, cfg, seed_smooth,
               recenter_rounds, n_out, cap, log=print):
    margin = float(cfg['vehicle_half_width']) + float(cfg['safety_margin'])
    raw_pts = seed_pts
    if seed_smooth is not None and raw_pts is not None:
        raw_pts = smooth_seed(raw_pts, n_out, seed_smooth, log=lambda m: None)
    gaps = np.linalg.norm(np.diff(raw_pts, axis=0, append=raw_pts[0:1]), axis=1)
    raw_pts = raw_pts[gaps > 1e-4]
    center_pts = resample_closed_curve(raw_pts, n_out, smooth_factor=0.02 * len(raw_pts))
    tangent, normals = compute_normals(center_pts)
    left_b, right_b = compute_track_bounds(center_pts, normals, combined_mask, resolution, origin)
    race_pts = optimize_raceline(center_pts, normals, left_b, right_b, margin,
                                 int(cfg['smoothing_iterations']), float(cfg['smoothing_step']))
    race_pts = resample_closed_curve(race_pts, n_out, smooth_factor=0.01 * n_out)
    for _ in range(int(recenter_rounds)):
        _, rc_normals = compute_normals(race_pts)
        rc_l, rc_r = compute_track_bounds(race_pts, rc_normals, combined_mask, resolution, origin)
        race_pts = race_pts + rc_normals * (0.5 * (np.asarray(rc_l) - np.asarray(rc_r)))[:, None]
        race_pts = resample_closed_curve(race_pts, n_out, smooth_factor=float(cfg['recenter_smooth']) * n_out)
    race_iters = int(cfg['race_iters'])
    if race_iters > 0 and len(walls) > 0:
        _, rl_normals = compute_normals(race_pts)
        race_pts = optimize_smooth(race_pts, rl_normals, walls, float(cfg['race_margin']), race_iters, 0.3,
                                   floor=float(cfg.get('clear_floor', 0.0)))
        race_pts = resample_closed_curve(race_pts, n_out, smooth_factor=0.0)
    race_pts = cap_curvature(race_pts, walls, float(cfg['race_margin']), cap,
                             int(cfg.get('kappa_rounds', 300)), n_out,
                             floor=float(cfg.get('kappa_floor', 0.24)),
                             allow=float(cfg.get('kappa_allow', 0.06)), log=log)
    kappa, ds, heading = path_curvature(race_pts)
    speed = velocity_profile(kappa, ds, float(cfg['max_speed']), float(cfg['a_lat_max']),
                             float(cfg['a_long_max']), float(cfg['v_floor']), float(cfg['yaw_rate_max']))
    _, path_normals = compute_normals(race_pts)
    lb, rb = exact_bounds(race_pts, path_normals, walls)
    data = {
        'path_xy': race_pts,
        'path_heading': heading,
        'path_speed': speed,
        'path_kappa': kappa,
        'path_ds': ds,
        'path_normals': path_normals,
        'left_b': np.asarray(lb),
        'right_b': np.asarray(rb),
        'walls': walls,
    }
    return data, score_candidate(race_pts, heading, kappa, ds, speed, walls, cap, path_normals)


def _build_one_safe(args):
    msgs = []
    try:
        data, sc = _build_one(*args, log=msgs.append)
        sc['msgs'] = msgs
        return data, sc
    except Exception as exc:
        return (None, f'{type(exc).__name__}: {exc}')


def build_global_path(cfg, log=print):
    map_yaml = cfg['map_yaml']
    world_file = cfg['world_file']
    n_out = int(cfg['path_points'])

    log(f'loading map {map_yaml}')
    free_mask, occ_mask, resolution, origin = load_occupancy(map_yaml)
    walls = load_world_walls(world_file)
    log(f'loaded {len(walls)} real wall boxes from world file')

    start_x = float(cfg.get('start_x', 0.0))
    start_y = float(cfg.get('start_y', 1.0))
    aligned_origin, offset, _ = align_map_origin(
        occ_mask, resolution, origin, walls, (0.0, start_y), log=log)
    if int(cfg.get('map_align', 1)):
        origin = aligned_origin
        seed_start = (start_x, start_y)
        log(f'map aligned to world, origin -> ({origin[0]:.2f}, {origin[1]:.2f})')
    else:
        seed_start = (start_x - offset[0], start_y - offset[1])
        log('map used as saved, no alignment applied')

    combined_mask = rasterize_walls(free_mask, resolution, origin, walls)

    seed_pts = None
    seed_mode = str(cfg.get('seed_mode', 'odom'))
    if seed_mode == 'odom':
        seed_pts = odom_seed(cfg.get('lap_odom', DEFAULT_LAP_ODOM), combined_mask, resolution, origin,
                             walls=walls, check_origin=aligned_origin, log=log)
        if seed_pts is None:
            log('odom seed unavailable, falling back to ridge following')
            seed_mode = 'ridge'
    if seed_pts is None and seed_mode == 'ridge':
        seed_pts = ridge_seed(combined_mask, resolution, origin, seed_start, 0.0,
                              walls_px=wall_mask(free_mask.shape, resolution, origin, walls), log=log)
        if seed_pts is None:
            log('ridge seed failed, falling back to radial scan')
    if seed_pts is None:
        seed_pts = extract_centerline(combined_mask, resolution, origin)
        seed_pts = project_clear(seed_pts, combined_mask, resolution, origin)

    cap = float(cfg.get('kappa_cap', 0.0))
    if cap <= 0.0:
        cap = min(math.tan(float(cfg.get('max_steer', 0.42))) / float(cfg.get('wheelbase', 0.24)),
                  float(cfg['a_lat_max']) / max(float(cfg['max_speed']) ** 2, 1e-6))

    def parse_variants(spec):
        out = []
        for tok in str(spec).split(','):
            tok = tok.strip()
            if not tok:
                continue
            a, _, b = tok.partition(':')
            out.append((int(a), int(b) if b else int(cfg['recenter_rounds'])))
        return out

    variants = parse_variants(cfg.get('candidates', '15:2,0:2,25:3'))
    if not variants:
        variants = [(int(cfg.get('seed_smooth', 15)), int(cfg['recenter_rounds']))]

    def run_set(vs):
        jobs = [(seed_pts, combined_mask, resolution, origin, walls, cfg, sm, rr, n_out, cap)
                for sm, rr in vs]
        results = None
        if int(cfg.get('parallel', 1)) and len(jobs) > 1:
            try:
                ctx = mp.get_context('fork')
                with ctx.Pool(processes=min(len(jobs), mp.cpu_count())) as pool:
                    results = pool.map(_build_one_safe, jobs)
            except Exception as exc:
                log(f'parallel candidate build failed ({type(exc).__name__}: {exc}), running serially')
                results = None
        if results is None:
            results = [_build_one_safe(j) for j in jobs]
        out = []
        for (sm, rr), res in zip(vs, results):
            if res is None or res[0] is None:
                log(f'candidate seed_smooth={sm} recenter={rr}: FAILED ({res[1] if res else "no result"})')
                continue
            data, sc = res
            bad = candidate_fails(sc)
            log(f'candidate seed_smooth={sm:2d} recenter={rr}: '
                f'len={sc["length"]:.2f} m  max|kappa|={sc["maxk"]:.2f}  '
                f'body clearance={sc["minclr"]:.4f} m  n<8cm={sc["n_lt08"]}  '
                f'est={sc["est"]:.2f} s  {"ok" if not bad else "rejected: " + bad[0]}')
            for m in sc.get('msgs', []):
                log('    ' + m)
            out.append((data, sc, sm, rr))
        return out

    wc = float(cfg.get('center_weight', 0.0))

    def pick(cands, only_ok):
        sel = [c for c in cands if not candidate_fails(c[1])] if only_ok else list(cands)
        if not sel:
            return None
        return min(sel, key=lambda c: candidate_rank(c[1], wc))

    cands = run_set(variants)
    best = pick(cands, True)
    if best is None:
        fallback = parse_variants(cfg.get('candidates2', ''))
        if fallback:
            log('no candidate met the safety limits, trying the fallback set')
            cands2 = run_set(fallback)
            best = pick(cands2, True) or pick(cands + cands2, False)
        else:
            best = pick(cands, False)
    if best is None:
        raise RuntimeError('every candidate failed')
    data, sc, sm, rr = best
    log(f'chosen candidate: seed_smooth={sm} recenter={rr} '
        f'(body clearance {sc["minclr"]:.4f} m, max|kappa| {sc["maxk"]:.2f})')
    sc.pop('msgs', None)
    data['score_minclr'] = np.asarray(sc['minclr'])
    data['score_n_lt08'] = np.asarray(sc['n_lt08'])
    data['score_pathclr'] = np.asarray(sc.get('pathclr', 9.0))
    return data


def save_global_path(data, cfg, npz_path):
    out = {k: np.asarray(v) for k, v in data.items()}
    for k in PATH_PARAM_KEYS:
        out['param_' + k] = np.asarray(cfg[k])
    np.savez_compressed(npz_path, **out)


def load_global_path(npz_path):
    z = np.load(npz_path, allow_pickle=False)
    data = {k: z[k] for k in z.files if not k.startswith('param_')}
    cfg = {}
    for k in z.files:
        if k.startswith('param_'):
            v = z[k]
            cfg[k[6:]] = v.item() if v.ndim == 0 else v
    return data, cfg


class RaceNodeComplete(Node):
    def __init__(self):
        super().__init__('race_node')
        self.declare_parameter('map_yaml', '/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml')
        self.declare_parameter('world_file', '/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world')
        self.declare_parameter('spawn_x', -0.2)
        self.declare_parameter('spawn_y', 0.80)
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('vehicle_half_width', 0.155)
        self.declare_parameter('safety_margin', 0.05)
        self.declare_parameter('max_speed', 1.0)
        self.declare_parameter('a_lat_max', 1.4)
        self.declare_parameter('a_long_max', 0.6)
        self.declare_parameter('v_floor', 0.2)
        self.declare_parameter('path_points', 800)
        self.declare_parameter('smoothing_iterations', 0)
        self.declare_parameter('smoothing_step', 0.3)
        self.declare_parameter('lookahead_base', 0.20)
        self.declare_parameter('lookahead_gain', 0.3)
        self.declare_parameter('wheelbase', 0.24)
        self.declare_parameter('max_steer', 0.42)
        self.declare_parameter('max_steer_cmd', 0.42)
        self.declare_parameter('steer_rate_limit', 1.0)
        self.declare_parameter('yaw_rate_max', 1.6)
        self.declare_parameter('control_rate', 30.0)
        self.declare_parameter('speed_cmd_gain', 1.0)
        self.declare_parameter('recenter_rounds', 2)
        self.declare_parameter('recenter_smooth', 0.03)
        self.declare_parameter('race_margin', 0.36)
        self.declare_parameter('race_iters', 3000)
        self.declare_parameter('seed_mode', 'odom')
        self.declare_parameter('kappa_cap', 0.0)
        self.declare_parameter('kappa_rounds', 300)
        self.declare_parameter('seed_smooth', 15)
        self.declare_parameter('candidates', '15:2,0:2,25:3')
        self.declare_parameter('clear_floor', 0.0)
        self.declare_parameter('parallel', 1)
        self.declare_parameter('center_weight', 0.0)
        self.declare_parameter('candidates2', '10:2,20:2,30:3,5:1')
        self.declare_parameter('kappa_floor', 0.24)
        self.declare_parameter('kappa_allow', 0.12)
        self.declare_parameter('lap_odom', DEFAULT_LAP_ODOM)
        self.declare_parameter('map_align', 1)
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 1.0)
        self.declare_parameter('avoid_enable', True)
        self.declare_parameter('obs_range', 4.0)
        self.declare_parameter('wall_ignore', 0.15)
        self.declare_parameter('obs_margin', 0.20)
        self.declare_parameter('wall_margin', 0.05)
        self.declare_parameter('avoid_speed', 1.0)
        self.declare_parameter('ramp_in', 2.5)
        self.declare_parameter('ramp_out', 1.5)
        self.declare_parameter('lidar_x', 0.124)
        self.declare_parameter('obs_memory', 3.0)
        self.declare_parameter('obs_min_hits', 2)
        self.declare_parameter('obs_lat_window', 0.35)
        self.declare_parameter('avoid_slack', 0.0)
        self.declare_parameter('obs_margin_max', 0.28)
        self.declare_parameter('avoid_slack_ref', 0.0)
        self.declare_parameter('avoid_speed_min', 1.0)
        self.declare_parameter('obs_margin_reserve', 0.05)
        self.declare_parameter('obs_detect_pad', 0.25)
        self.declare_parameter('narrow_gap_pad', 0.0)
        self.declare_parameter('narrow_speed', 1.0)
        self.declare_parameter('narrow_window', 1.0)
        self.declare_parameter('ramp_in_narrow', 0.0)
        self.declare_parameter('narrow_gate', 0.25)
        self.declare_parameter('obs_hold', 0.0)
        self.declare_parameter('tight_slack', 0.0)
        self.declare_parameter('odom_timeout', 0.2)
        self.declare_parameter('odom_timeout_wall', 1.0)

        map_yaml = self.get_parameter('map_yaml').value
        world_file = self.get_parameter('world_file').value
        self.frame_id = self.get_parameter('frame_id').value
        margin = float(self.get_parameter('vehicle_half_width').value) + float(self.get_parameter('safety_margin').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.speed_cmd_gain = float(self.get_parameter('speed_cmd_gain').value)
        a_lat_max = float(self.get_parameter('a_lat_max').value)
        a_long_max = float(self.get_parameter('a_long_max').value)
        v_floor = float(self.get_parameter('v_floor').value)
        n_out = int(self.get_parameter('path_points').value)
        iters = int(self.get_parameter('smoothing_iterations').value)
        step_size = float(self.get_parameter('smoothing_step').value)
        self.ld_base = float(self.get_parameter('lookahead_base').value)
        self.ld_gain = float(self.get_parameter('lookahead_gain').value)
        control_rate = float(self.get_parameter('control_rate').value)
        self.wheelbase = float(self.get_parameter('wheelbase').value)
        max_steer_cmd = float(self.get_parameter('max_steer_cmd').value)
        self.max_curvature = math.tan(max_steer_cmd) / self.wheelbase
        self.steer_rate_limit = float(self.get_parameter('steer_rate_limit').value)
        yaw_rate_max = float(self.get_parameter('yaw_rate_max').value)
        self.prev_steer = 0.0
        self.last_control_time = None

        t_path0 = time.time()
        self.declare_parameter('global_path_file', DEFAULT_GLOBAL_PATH_NPZ)
        npz_path = self.get_parameter('global_path_file').value
        cfg = {k: self.get_parameter(k).value for k in PATH_PARAM_KEYS}
        data = None
        if npz_path and os.path.isfile(npz_path):
            try:
                data, file_cfg = load_global_path(npz_path)
                self.get_logger().info(f'loaded global path from {npz_path}')
                for k in PATH_PARAM_KEYS:
                    if k not in file_cfg:
                        self.get_logger().warn(f'global_path.npz missing param {k}')
                        continue
                    fv, pv = file_cfg[k], cfg[k]
                    same = (abs(float(fv) - float(pv)) < 1e-9) if isinstance(pv, (int, float)) and not isinstance(pv, bool) else (str(fv) == str(pv))
                    if not same:
                        self.get_logger().warn(f'param {k}: node default {pv} != file {fv}, using file value')
                    cfg[k] = fv
            except Exception as exc:
                self.warn_no_precomputed_path(npz_path, f'failed to load: {exc}')
                data = None
        else:
            self.warn_no_precomputed_path(npz_path, 'file not found')
        if data is None:
            map_yaml_cfg = cfg.get('map_yaml')
            if not map_yaml_cfg or not os.path.isfile(map_yaml_cfg):
                bar = '!' * 78
                for line in ('', bar,
                             '  CANNOT START - no global path and no map',
                             '  global path npz : ' + str(npz_path),
                             '  map yaml        : ' + str(map_yaml_cfg),
                             '',
                             '  Build the map first, then the path:',
                             '    ros2 run nav2_map_server map_saver_cli -f <ws>/maps/track_newmap '
                             '--ros-args -p map_subscribe_transient_local:=false -p use_sim_time:=true',
                             '    python3 complete/precompute_path.py',
                             bar, ''):
                    print(line, flush=True)
                self.get_logger().error('no global path npz and no map yaml, shutting down')
                raise SystemExit(1)
            try:
                data = build_global_path(cfg, log=self.get_logger().info)
            except Exception as exc:
                bar = '!' * 78
                for line in ('', bar,
                             '  CANNOT START - runtime path computation failed',
                             '  ' + type(exc).__name__ + ': ' + str(exc),
                             '  run:  python3 complete/precompute_path.py',
                             bar, ''):
                    print(line, flush=True)
                self.get_logger().error(f'runtime path computation failed: {exc}')
                raise SystemExit(1)

        self.max_speed = float(cfg['max_speed'])
        race_pts = np.asarray(data['path_xy'], dtype=np.float64)
        kappa = np.asarray(data['path_kappa'], dtype=np.float64)
        ds = np.asarray(data['path_ds'], dtype=np.float64)
        speed = np.asarray(data['path_speed'], dtype=np.float64)
        walls = np.asarray(data['walls'], dtype=np.float64)
        heading = np.asarray(data['path_heading'], dtype=np.float64)

        self.path_xy = race_pts
        self.path_heading = heading
        self.path_speed = speed
        self.path_s = np.concatenate([[0.0], np.cumsum(ds)])[:-1]
        self.path_len = ds.sum()
        self.n_path = len(race_pts)
        self.path_normals = np.asarray(data['path_normals'], dtype=np.float64)
        self.left_b = np.asarray(data['left_b'], dtype=np.float64)
        self.right_b = np.asarray(data['right_b'], dtype=np.float64)
        self.walls = walls
        self.last_obs_log = 0.0
        self.t_path_build = time.time() - t_path0
        self.avoid_enable = bool(self.get_parameter('avoid_enable').value)
        self.obs_range = float(self.get_parameter('obs_range').value)
        self.wall_ignore = float(self.get_parameter('wall_ignore').value)
        self.half_width = float(self.get_parameter('vehicle_half_width').value)
        self.obs_need = self.half_width + float(self.get_parameter('obs_margin').value)
        self.wall_margin = float(self.get_parameter('wall_margin').value)
        self.avoid_speed = float(self.get_parameter('avoid_speed').value)
        mean_ds = self.path_len / self.n_path
        self.ramp_in_pts = max(2, int(round(float(self.get_parameter('ramp_in').value) / mean_ds)))
        self.ramp_out_pts = max(2, int(round(float(self.get_parameter('ramp_out').value) / mean_ds)))
        self.n_ahead = int(round(self.obs_range / mean_ds)) + self.ramp_in_pts
        self.gap_pts = max(2, int(round(0.5 / mean_ds)))
        self.lat_pts = max(1, int(round(float(self.get_parameter('obs_lat_window').value) / mean_ds)))
        self.avoid_slack = float(self.get_parameter('avoid_slack').value)
        self.obs_need_max = float(self.get_parameter('obs_margin_max').value) + self.half_width
        self.avoid_slack_ref = float(self.get_parameter('avoid_slack_ref').value)
        self.avoid_speed_min = float(self.get_parameter('avoid_speed_min').value)
        self.obs_need_reserve = float(self.get_parameter('obs_margin_reserve').value)
        self.obs_detect_pad = float(self.get_parameter('obs_detect_pad').value)
        self.narrow_pad = float(self.get_parameter('narrow_gap_pad').value)
        self.narrow_speed = float(self.get_parameter('narrow_speed').value)
        self.narrow_pts = max(1, int(round(float(self.get_parameter('narrow_window').value) / mean_ds)))
        self.ramp_in_narrow_pts = int(round(float(self.get_parameter('ramp_in_narrow').value) / mean_ds))
        self.narrow_gate = float(self.get_parameter('narrow_gate').value)
        self.obs_hold_pts = int(round(float(self.get_parameter('obs_hold').value) / mean_ds))
        self.tight_slack = float(self.get_parameter('tight_slack').value)
        self.speed_cap_full = np.full(self.n_path, self.max_speed)
        self.lidar_x = float(self.get_parameter('lidar_x').value)
        self.obs_memory = float(self.get_parameter('obs_memory').value)
        self.obs_min_hits = int(self.get_parameter('obs_min_hits').value)
        self.obs_cells = {}
        self.offset_full = np.zeros(self.n_path)
        self.avoiding = False

        min_real_clear = min(wall_clearance(walls, x, y) for x, y in race_pts)
        self.get_logger().info(
            f'path ready: {self.n_path} points, length {self.path_len:.2f} m, '
            f'max speed {speed.max():.2f} m/s, min speed {speed.min():.2f} m/s, '
            f'max |kappa|={np.abs(kappa).max():.3f}, min real-wall clearance on path={min_real_clear:.3f} m'
        )

        latched_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.path_pub = self.create_publisher(Path, '/race_path', latched_qos)
        self.publish_path()

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.local_pub = self.create_publisher(Path, '/local_path', 10)
        self.obs_pub = self.create_publisher(Marker, '/obstacles', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.on_scan, 10)

        self.odom_timeout = float(self.get_parameter('odom_timeout').value)
        self.odom_timeout_wall = float(self.get_parameter('odom_timeout_wall').value)
        self.sim_time = None
        self.last_odom_sim = None
        self.last_odom_wall = None
        self.last_stale_log = 0.0
        clock_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.clock_sub = self.create_subscription(Clock, '/clock', self.on_clock, clock_qos)
        self.have_odom = False
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.nearest_idx = 0
        self.lap_start_time = None
        self.lap_count = 0
        self.initialized = False

        self.get_logger().info(
            f'global path ready in {self.t_path_build:.2f} s, node startup {time.time() - _PROC_T0:.2f} s'
        )
        self.timer = self.create_timer(1.0 / control_rate, self.control_step)
        self.declare_parameter('wait_start', True)
        self.started = not bool(self.get_parameter('wait_start').value)
        if not self.started:
            threading.Thread(target=self.wait_enter, daemon=True).start()

    def warn_no_precomputed_path(self, npz_path, reason):
        bar = '!' * 78
        for line in (bar,
                     '!!  GLOBAL PATH FILE NOT USABLE  -  ' + reason,
                     '!!  path: ' + str(npz_path),
                     '!!  FALLING BACK TO RUNTIME PATH COMPUTATION (takes about 40-60 s)',
                     '!!  run:  python3 complete/precompute_path.py   to regenerate the file',
                     bar):
            self.get_logger().error(line)
        print('\n'.join(('', bar,
                          '  GLOBAL PATH FILE NOT USABLE - ' + reason,
                          '  ' + str(npz_path),
                          '  computing global path at runtime, this takes about 40-60 s',
                          bar, '')), flush=True)

    def wait_enter(self):
        self.get_logger().info('READY - type go and press Enter')
        while True:
            try:
                cmd = input().strip().lower()
            except EOFError:
                return
            if cmd == 'go':
                break
            self.get_logger().info('type go to start')
        self.started = True
        self.get_logger().info('GO')

    def publish_path(self):
        msg = Path()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        for i in range(self.n_path):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(self.path_xy[i, 0])
            ps.pose.position.y = float(self.path_xy[i, 1])
            qx, qy, qz, qw = yaw_to_quat(float(self.path_heading[i]))
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            msg.poses.append(ps)
        msg.poses.append(msg.poses[0])
        self.path_pub.publish(msg)

    def on_scan(self, msg):
        if not self.have_odom or not self.initialized:
            return
        now = time.time()
        if self.avoid_enable:
            r = np.asarray(msg.ranges, dtype=np.float64)
            ang = msg.angle_min + np.arange(len(r)) * msg.angle_increment
            ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, self.obs_range))
            if np.any(ok):
                lx = self.x + self.lidar_x * math.cos(self.yaw)
                ly = self.y + self.lidar_x * math.sin(self.yaw)
                a = self.yaw + ang[ok]
                px = lx + r[ok] * np.cos(a)
                py = ly + r[ok] * np.sin(a)
                clr = exact_clear(self.walls, np.stack([px, py], axis=1))
                sel = clr > self.wall_ignore
                for cx, cy in zip(np.round(px[sel] / 0.05).astype(int), np.round(py[sel] / 0.05).astype(int)):
                    key = (int(cx), int(cy))
                    self.obs_cells[key] = (now, self.obs_cells.get(key, (now, 0))[1] + 1)
        self.obs_cells = {k: v for k, v in self.obs_cells.items() if now - v[0] < self.obs_memory}
        good = [k for k, v in self.obs_cells.items() if v[1] >= self.obs_min_hits]
        obs = np.array(good, dtype=np.float64) * 0.05 if good else np.zeros((0, 2))
        if len(obs) and now - self.last_obs_log > 2.0:
            self.last_obs_log = now
            dd = np.hypot(obs[:, 0] - self.x, obs[:, 1] - self.y)
            self.get_logger().info(f'obstacle cells {len(obs)}, nearest {dd.min():.2f} m')
        idxs, off, info, cap = avoid_offsets(
            obs, self.path_xy, self.path_normals, self.left_b, self.right_b, self.nearest_idx, 5, self.n_ahead,
            self.obs_need, self.wall_margin, self.half_width, self.ramp_in_pts, self.ramp_out_pts,
            self.offset_full, self.gap_pts, self.lat_pts, self.avoid_slack,
            self.obs_need_max, self.avoid_slack_ref, self.avoid_speed_min, self.avoid_speed,
            self.obs_need_reserve, self.obs_detect_pad,
            self.narrow_pad, self.narrow_speed, self.narrow_pts, self.ramp_in_narrow_pts,
            self.narrow_gate, self.obs_hold_pts, self.tight_slack)
        self.offset_full[:] = 0.0
        self.offset_full[idxs] = off
        self.speed_cap_full[:] = self.max_speed
        self.speed_cap_full[idxs] = cap
        active = bool(np.any(np.abs(off) > 0.02))
        if os.environ.get('AVOID_DBG') and info and now - getattr(self, '_dbg_t', 0.0) > 0.25:
            self._dbg_t = now
            for ia, ib, o, feasible, dbg in info:
                self.get_logger().info(
                    'DBG idx %d-%d o=%+.3f lat=[%+.3f,%+.3f] slack_l=%+.3f slack_r=%+.3f '
                    'need=%.3f d=%.2f yawerr=%+.1fdeg woff=%+.3f'
                    % (ia, ib, o, dbg['lat_min'], dbg['lat_max'],
                       dbg['slack_l'], dbg['slack_r'], dbg.get('need', 0.0),
                       float(np.hypot(self.path_xy[ia, 0] - self.x, self.path_xy[ia, 1] - self.y)),
                       math.degrees(math.atan2(math.sin(self.yaw - self.path_heading[self.nearest_idx]),
                                               math.cos(self.yaw - self.path_heading[self.nearest_idx]))),
                       float(np.dot(np.array([self.x, self.y]) - self.path_xy[self.nearest_idx],
                                    self.path_normals[self.nearest_idx]))))
        if active and not self.avoiding:
            for ia, ib, o, feasible, dbg in info:
                side = 'left' if o > 0 else 'right'
                self.get_logger().info(f'obstacle on path idx {ia}-{ib}: pass {side}, offset {o:+.2f} m, feasible={feasible}')
                if dbg is not None and os.environ.get('AVOID_DBG'):
                    self.get_logger().info(
                        '  room_l=%.3f room_r=%.3f rroom_l=%.3f rroom_r=%.3f o_l=%+.3f o_r=%+.3f '
                        'ok_l=%s ok_r=%s slack_l=%+.3f slack_r=%+.3f prev=%+.3f lat=[%+.2f,%+.2f]'
                        % (dbg['room_l'], dbg['room_r'], dbg['rroom_l'], dbg['rroom_r'],
                           dbg['o_l'], dbg['o_r'], dbg['ok_l'], dbg['ok_r'],
                           dbg['slack_l'], dbg['slack_r'], dbg['prev'],
                           dbg['lat_min'], dbg['lat_max']))
        if not active and self.avoiding:
            self.get_logger().info('obstacle passed, back to global path')
        self.avoiding = active
        stamp = self.get_clock().now().to_msg()
        lp = Path()
        lp.header.frame_id = self.frame_id
        lp.header.stamp = stamp
        for i, o in zip(idxs, off):
            ps = PoseStamped()
            ps.header = lp.header
            ps.pose.position.x = float(self.path_xy[i, 0] + self.path_normals[i, 0] * o)
            ps.pose.position.y = float(self.path_xy[i, 1] + self.path_normals[i, 1] * o)
            qx, qy, qz, qw = yaw_to_quat(float(self.path_heading[i]))
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            lp.poses.append(ps)
        self.local_pub.publish(lp)
        mk = Marker()
        mk.header.frame_id = self.frame_id
        mk.header.stamp = stamp
        mk.ns = 'obstacles'
        mk.id = 0
        mk.type = Marker.POINTS
        mk.action = Marker.ADD
        mk.scale.x = 0.06
        mk.scale.y = 0.06
        mk.color.r = 1.0
        mk.color.a = 1.0
        mk.pose.orientation.w = 1.0
        for ox, oy in obs:
            mk.points.append(Point(x=float(ox), y=float(oy), z=0.1))
        self.obs_pub.publish(mk)

    def on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def odom_stale(self):
        if self.last_odom_wall is None:
            return False
        if time.time() - self.last_odom_wall > self.odom_timeout_wall:
            return True
        if self.sim_time is not None and self.last_odom_sim is not None:
            return (self.sim_time - self.last_odom_sim) > self.odom_timeout
        return False

    def on_odom(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.last_odom_sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.last_odom_wall = time.time()
        self.have_odom = True

    def find_nearest_global(self):
        d = np.hypot(self.path_xy[:, 0] - self.x, self.path_xy[:, 1] - self.y)
        return int(np.argmin(d))

    def find_nearest(self):
        window = 40
        lo = self.nearest_idx - window
        idxs = (np.arange(lo, lo + 2 * window) % self.n_path)
        d = np.hypot(self.path_xy[idxs, 0] - self.x, self.path_xy[idxs, 1] - self.y)
        best = idxs[np.argmin(d)]
        return int(best)

    def target_index(self, start_idx, lookahead):
        s0 = self.path_s[start_idx]
        target_s = (s0 + lookahead) % self.path_len
        idx = int(np.searchsorted(self.path_s, target_s) % self.n_path)
        return idx

    def min_speed_over_arc(self, start_idx, end_idx):
        if end_idx >= start_idx:
            return float(self.path_speed[start_idx:end_idx + 1].min())
        wrapped = np.concatenate([self.path_speed[start_idx:], self.path_speed[:end_idx + 1]])
        return float(wrapped.min())

    def control_step(self):
        if not self.have_odom:
            return
        if not self.started:
            self.cmd_pub.publish(Twist())
            return
        if self.odom_stale():
            self.cmd_pub.publish(Twist())
            self.prev_steer = 0.0
            now_w = time.time()
            if now_w - self.last_stale_log > 1.0:
                self.last_stale_log = now_w
                self.get_logger().warn('odom stale, holding stop')
            return

        if not self.initialized:
            self.nearest_idx = self.find_nearest_global()
            self.lap_start_time = time.time()
            self.progress = 0
            self.initialized = True
        else:
            idx = self.find_nearest()
            d = (idx - self.nearest_idx) % self.n_path
            if d > self.n_path // 2:
                d -= self.n_path
            self.progress += d
            if self.progress >= self.n_path:
                now = time.time()
                self.lap_count += 1
                self.get_logger().info(f'lap {self.lap_count} time: {now - self.lap_start_time:.2f} s')
                self.lap_start_time = now
                self.progress -= self.n_path
            self.nearest_idx = idx
        idx = self.nearest_idx

        speed_est = max(self.path_speed[idx], 0.1)
        lookahead = self.ld_base + self.ld_gain * speed_est
        tgt_idx = self.target_index(idx, lookahead)
        tx = self.path_xy[tgt_idx, 0] + self.path_normals[tgt_idx, 0] * self.offset_full[tgt_idx]
        ty = self.path_xy[tgt_idx, 1] + self.path_normals[tgt_idx, 1] * self.offset_full[tgt_idx]

        dx = tx - self.x
        dy = ty - self.y
        local_x = math.cos(-self.yaw) * dx - math.sin(-self.yaw) * dy
        local_y = math.sin(-self.yaw) * dx + math.cos(-self.yaw) * dy
        ld2 = local_x * local_x + local_y * local_y
        if ld2 < 1e-6:
            curvature = 0.0
        else:
            curvature = 2.0 * local_y / ld2
        curvature = max(-self.max_curvature, min(self.max_curvature, curvature))

        now_t = time.time()
        dt = 1.0 / 30.0 if self.last_control_time is None else max(1e-3, now_t - self.last_control_time)
        self.last_control_time = now_t
        steer_angle = math.atan(self.wheelbase * curvature)
        max_delta = self.steer_rate_limit * dt
        steer_angle = max(self.prev_steer - max_delta, min(self.prev_steer + max_delta, steer_angle))
        self.prev_steer = steer_angle
        curvature = math.tan(steer_angle) / self.wheelbase

        cmd_speed = min(self.min_speed_over_arc(idx, tgt_idx), self.max_speed)
        if self.avoiding:
            cmd_speed = min(cmd_speed, self.avoid_speed, float(self.speed_cap_full[idx]))
        cmd_speed = max(cmd_speed, 0.1) * self.speed_cmd_gain
        angular_z = curvature * cmd_speed

        out = Twist()
        out.linear.x = float(cmd_speed)
        out.angular.z = float(angular_z)
        self.cmd_pub.publish(out)


def _force_udp_dds():
    if os.environ.get('RACE_NODE_ALLOW_SHM'):
        return
    if os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'):
        return
    prof = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fastdds_udp.xml')
    if os.path.isfile(prof):
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = prof


def main():
    _force_udp_dds()
    rclpy.init()
    node = RaceNodeComplete()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException, rclpy._rclpy_pybind11.RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
