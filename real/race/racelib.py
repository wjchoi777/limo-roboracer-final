#!/usr/bin/env python3
import hashlib
import math
import os
import time

import numpy as np
import yaml

INF = 1e20


def load_pgm(path):
    with open(path, 'rb') as fh:
        raw = fh.read()
    if raw[:2] not in (b'P5', b'P2'):
        raise ValueError('%s is not a binary or ascii PGM' % path)
    magic = raw[:2]
    fields = []
    i = 2
    while len(fields) < 3:
        while i < len(raw) and raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b'#':
            while i < len(raw) and raw[i:i + 1] not in (b'\n', b'\r'):
                i += 1
            continue
        j = i
        while j < len(raw) and not raw[j:j + 1].isspace():
            j += 1
        fields.append(int(raw[i:j]))
        i = j
    w, h, maxval = fields
    i += 1
    if magic == b'P5':
        dtype = np.uint8 if maxval < 256 else '>u2'
        img = np.frombuffer(raw, dtype=dtype, count=w * h, offset=i).reshape(h, w)
        img = img.astype(np.float64)
    else:
        img = np.array(raw[i:].split(), dtype=np.float64).reshape(h, w)
    if maxval != 255 and maxval > 0:
        img = img * (255.0 / maxval)
    return img


def save_pgm(path, img):
    a = np.clip(np.asarray(img), 0, 255).astype(np.uint8)
    h, w = a.shape
    with open(path, 'wb') as fh:
        fh.write(b'P5\n%d %d\n255\n' % (w, h))
        fh.write(a.tobytes())


def load_map(yaml_path):
    with open(yaml_path) as fh:
        meta = yaml.safe_load(fh)
    base = os.path.dirname(os.path.abspath(yaml_path))
    image_path = meta['image']
    if not os.path.isabs(image_path):
        image_path = os.path.join(base, image_path)
    img = load_pgm(image_path)
    resolution = float(meta['resolution'])
    origin = meta['origin']
    negate = int(meta.get('negate', 0))
    mode = meta.get('mode', 'trinary')
    if len(origin) > 2 and abs(float(origin[2])) > 1e-6:
        raise ValueError('map %s has a rotated origin (yaw %.4f rad); rotated maps '
                         'are not supported, re-save the map with yaw 0'
                         % (yaml_path, float(origin[2])))
    px = img if negate == 0 else (255.0 - img)
    occupied_thresh = float(meta.get('occupied_thresh', 0.65))
    free_thresh = float(meta.get('free_thresh', 0.25))
    occ_prob = 1.0 - px / 255.0
    if mode == 'trinary':
        free_mask = px >= 250.0
        occ_mask = px <= 10.0
    elif mode in ('scale', 'raw'):
        free_mask = occ_prob < free_thresh
        occ_mask = occ_prob > occupied_thresh
    else:
        raise ValueError('map %s has unsupported mode "%s"' % (yaml_path, mode))
    return free_mask, occ_mask, resolution, (float(origin[0]), float(origin[1])), image_path


def file_sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def edt_px(mask, max_px=None):
    free = np.asarray(mask, dtype=bool)
    h, w = free.shape
    if max_px is None:
        max_px = int(math.hypot(h, w)) + 1
    big = float(max_px + 1)
    d1 = np.where(free, big, 0.0)
    for i in range(1, h):
        np.minimum(d1[i], d1[i - 1] + 1.0, out=d1[i])
    for i in range(h - 2, -1, -1):
        np.minimum(d1[i], d1[i + 1] + 1.0, out=d1[i])
    np.minimum(d1, big, out=d1)
    f = d1 * d1
    best = f.copy()
    for k in range(1, int(max_px) + 1):
        kk = float(k * k)
        if kk >= big * big:
            break
        shifted = np.empty_like(f)
        shifted[:, :w - k] = f[:, k:]
        shifted[:, w - k:] = big * big
        np.minimum(best, shifted + kk, out=best)
        shifted[:, k:] = f[:, :w - k]
        shifted[:, :k] = big * big
        np.minimum(best, shifted + kk, out=best)
    out = np.sqrt(best)
    return np.minimum(out, float(max_px))


def edt_m(mask, resolution, max_dist=4.0):
    return edt_px(mask, int(math.ceil(max_dist / resolution)) + 1) * resolution


def _row_runs(row):
    idx = np.flatnonzero(np.diff(np.concatenate(([0], row.view(np.int8), [0]))))
    return idx[0::2], idx[1::2]


def label_components(mask, diagonal=True):
    m = np.asarray(mask, dtype=bool)
    h, w = m.shape
    labels = np.zeros((h, w), dtype=np.int32)
    parent = [0]

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[max(ra, rb)] = min(ra, rb)

    prev = []
    for y in range(h):
        starts, ends = _row_runs(m[y])
        cur = []
        for s, e in zip(starts, ends):
            lab = 0
            pad = 1 if diagonal else 0
            for ps, pe, pl in prev:
                if ps - pad < e and s < pe + pad:
                    if lab == 0:
                        lab = pl
                    else:
                        union(lab, pl)
            if lab == 0:
                parent.append(len(parent))
                lab = len(parent) - 1
            labels[y, s:e] = lab
            cur.append((s, e, lab))
        prev = cur
    if len(parent) == 1:
        return labels, 0
    roots = np.array([find(i) for i in range(len(parent))], dtype=np.int32)
    uniq = np.unique(roots[1:])
    remap = np.zeros(len(parent), dtype=np.int32)
    for new, old in enumerate(uniq, start=1):
        remap[roots == old] = new
    remap[0] = 0
    labels = remap[labels]
    return labels, len(uniq)


def component_sizes(labels, n):
    if n == 0:
        return np.zeros(1, dtype=np.int64)
    return np.bincount(labels.ravel(), minlength=n + 1)


def pixel_to_world(px, py, h, resolution, origin):
    return (origin[0] + (px + 0.5) * resolution,
            origin[1] + (h - 1 - py + 0.5) * resolution)


def world_to_pixel(wx, wy, h, resolution, origin):
    return ((wx - origin[0]) / resolution - 0.5,
            (h - 1) - ((wy - origin[1]) / resolution - 0.5))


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


class WallField:
    def __init__(self, free_mask, resolution, origin, max_dist=4.0):
        self.free = np.asarray(free_mask, dtype=bool)
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))
        self.shape = self.free.shape
        self.max_dist = float(max_dist)
        self.clear = edt_m(self.free, self.resolution, self.max_dist)

    def clearance(self, x, y):
        h = self.shape[0]
        px, py = world_to_pixel(np.asarray(x, dtype=np.float64),
                                np.asarray(y, dtype=np.float64), h,
                                self.resolution, self.origin)
        out = sample_field(self.clear, px, py)
        inside = (px >= 0) & (px < self.shape[1]) & (py >= 0) & (py < h)
        return np.where(inside, out, 0.0)

    def clearance_pts(self, pts):
        pts = np.asarray(pts, dtype=np.float64)
        if len(pts) == 0:
            return np.zeros(0)
        return self.clearance(pts[:, 0], pts[:, 1])

    def clearance_at(self, x, y):
        return float(self.clearance(np.array([x]), np.array([y]))[0])

    def is_free(self, x, y):
        h = self.shape[0]
        px, py = world_to_pixel(x, y, h, self.resolution, self.origin)
        ix, iy = int(round(px)), int(round(py))
        if ix < 0 or iy < 0 or ix >= self.shape[1] or iy >= h:
            return False
        return bool(self.free[iy, ix])


def ray_free_len(field, x, y, dx, dy, limit):
    step = field.resolution * 0.5
    n = max(1, int(limit / step))
    t = 0.0
    for i in range(1, n + 1):
        t = i * step
        if not field.is_free(x + dx * t, y + dy * t):
            return t - step
    return t


def ray_clearance(free_mask, resolution, origin, origin_xy, direction_xy, max_dist, step=None):
    h, w = free_mask.shape
    step = step or resolution * 0.5
    n_steps = max(1, int(max_dist / step))
    d = np.arange(1, n_steps + 1) * step
    wx = origin_xy[0] + direction_xy[0] * d
    wy = origin_xy[1] + direction_xy[1] * d
    px, py = world_to_pixel(wx, wy, h, resolution, origin)
    inside = (px >= 0) & (px < w) & (py >= 0) & (py < h)
    if not np.any(inside):
        return 0.0
    occ = ~sample_mask(free_mask, px, py)
    hit = np.where(occ | ~inside)[0]
    limit = hit[0] if len(hit) else n_steps
    return float(d[limit - 1]) if limit > 0 else 0.0


def track_bounds(pts, normals, free_mask, resolution, origin, max_width=3.0, step=None):
    left = np.zeros(len(pts))
    right = np.zeros(len(pts))
    for i in range(len(pts)):
        left[i] = ray_clearance(free_mask, resolution, origin, pts[i], normals[i], max_width, step)
        right[i] = ray_clearance(free_mask, resolution, origin, pts[i], -normals[i], max_width, step)
    return left, right


def fill_small_holes(mask, resolution, max_area_m2=1.2, occ_mask=None):
    holes = ~np.asarray(mask, dtype=bool)
    lab, n = label_components(holes)
    if n == 0:
        return np.array(mask, dtype=bool)
    out = np.array(mask, dtype=bool)
    sizes = component_sizes(lab, n)
    max_px = max_area_m2 / (resolution * resolution)
    border = set(np.unique(np.concatenate([lab[0], lab[-1], lab[:, 0], lab[:, -1]])).tolist())
    for i in range(1, n + 1):
        if sizes[i] > max_px or i in border:
            continue
        sel = lab == i
        if occ_mask is not None and bool((sel & occ_mask).any()):
            continue
        out[sel] = True
    return out


def drivable_mask(free_mask, occ_mask, resolution, origin, start_xy=None,
                  hole_fill_max_m2=1.2, log=None):
    free = np.asarray(free_mask, dtype=bool)
    occ = np.asarray(occ_mask, dtype=bool)
    filled = fill_small_holes(free, resolution, hole_fill_max_m2, occ)
    lab, n = label_components(filled)
    if n == 0:
        return filled
    sizes = component_sizes(lab, n)
    li = 0
    if start_xy is not None:
        h, w = free.shape
        px, py = world_to_pixel(start_xy[0], start_xy[1], h, resolution, origin)
        ix, iy = int(round(px)), int(round(py))
        if 0 <= ix < w and 0 <= iy < h:
            li = int(lab[iy, ix])
    if li == 0:
        li = int(np.argmax(sizes[1:])) + 1
    out = lab == li
    if log is not None:
        log('drivable mask: filled %d unknown cells inside the corridor, kept the component '
            'with %d of %d free cells'
            % (int(filled.sum() - free.sum()), int(out.sum()), int(free.sum())))
    return out


def erode_disk(mask, radius_m, resolution):
    if radius_m <= 0.0:
        return np.array(mask, dtype=bool)
    r_px = radius_m / resolution
    return edt_px(mask, int(math.ceil(r_px)) + 2) > r_px


def corridor_mask(free_mask, resolution, origin, erode_m, start_xy, occ_mask=None,
                  hole_fill_max_m2=1.2):
    filled = fill_small_holes(free_mask, resolution, hole_fill_max_m2, occ_mask)
    er = erode_disk(filled, erode_m, resolution) if erode_m > 0.0 else filled
    if not er.any():
        return filled
    lab, n = label_components(er)
    if n == 0:
        return filled
    h, w = free_mask.shape
    px, py = world_to_pixel(start_xy[0], start_xy[1], h, resolution, origin)
    ix, iy = int(round(px)), int(round(py))
    li = int(lab[iy, ix]) if (0 <= ix < w and 0 <= iy < h) else 0
    if li == 0:
        li = int(np.argmax(component_sizes(lab, n)[1:])) + 1
    return lab == li


def remove_detached_blobs(occ_mask, resolution, min_area_m2=0.10, attach_dist_m=0.12):
    occ = np.asarray(occ_mask, dtype=bool)
    lab, n = label_components(occ)
    if n <= 1:
        return occ, []
    sizes = component_sizes(lab, n)
    main = int(np.argmax(sizes[1:])) + 1
    gap_cap = max(attach_dist_m * 8.0, 1.0)
    main_dist = edt_m(~(lab == main), resolution, gap_cap)
    removed = []
    out = occ.copy()
    min_px = min_area_m2 / (resolution * resolution)
    for i in range(1, n + 1):
        if i == main:
            continue
        sel = lab == i
        area_px = int(sizes[i])
        gap = float(main_dist[sel].min())
        if area_px >= min_px or gap <= attach_dist_m:
            continue
        out[sel] = False
        ys, xs = np.nonzero(sel)
        removed.append({
            'label': i,
            'area_px': area_px,
            'area_m2': area_px * resolution * resolution,
            'gap_to_main_m': gap,
            'gap_saturated': bool(gap >= gap_cap - 1e-9),
            'centre_px': [float(xs.mean()), float(ys.mean())],
        })
    return out, removed


def smooth_circ_pts(pts, win):
    win = int(win)
    if win < 3 or len(pts) < win * 2:
        return np.asarray(pts, dtype=np.float64)
    if win % 2 == 0:
        win += 1
    half = win // 2
    ext = np.concatenate([pts[-half:], pts, pts[:half]], axis=0)
    ker = np.ones(win) / float(win)
    sx = np.convolve(ext[:, 0], ker, mode='valid')
    sy = np.convolve(ext[:, 1], ker, mode='valid')
    return np.stack([sx, sy], axis=1)


def smooth_circ(off, w):
    w = int(w)
    if w < 3 or len(off) < w * 2:
        return np.asarray(off, dtype=np.float64)
    k = np.ones(w) / w
    pad = np.concatenate([off[-(w // 2):], off, off[:w // 2]])
    return np.convolve(pad, k, mode='valid')[:len(off)]


def laplacian_smooth_closed(pts, iters, factor=0.5):
    p = np.asarray(pts, dtype=np.float64).copy()
    if iters <= 0 or len(p) < 5:
        return p
    for _ in range(int(iters)):
        p += factor * (0.5 * (np.roll(p, 1, axis=0) + np.roll(p, -1, axis=0)) - p)
    return p


def resample_closed(pts, n_out, smooth_win=0, smooth_iters=0):
    p = np.asarray(pts, dtype=np.float64)
    if smooth_win and int(smooth_win) >= 3:
        p = smooth_circ_pts(p, smooth_win)
    if smooth_iters and int(smooth_iters) > 0:
        p = _resample_arc(p, n_out)
        p = laplacian_smooth_closed(p, int(smooth_iters))
    closed = np.vstack([p, p[0:1]])
    seg = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    keep = np.concatenate([[True], seg[:-1] > 1e-9])
    closed = np.vstack([p[keep], p[keep][0:1]])
    seg = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(s[-1])
    if total <= 0.0:
        return np.repeat(p[0:1], n_out, axis=0)
    target = np.linspace(0.0, total, n_out, endpoint=False)
    x = np.interp(target, s, closed[:, 0])
    y = np.interp(target, s, closed[:, 1])
    return np.stack([x, y], axis=1)


def _resample_arc(pts, n_out):
    p = np.asarray(pts, dtype=np.float64)
    closed = np.vstack([p, p[0:1]])
    seg = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(s[-1])
    if total <= 0.0:
        return np.repeat(p[0:1], n_out, axis=0)
    target = np.linspace(0.0, total, n_out, endpoint=False)
    return np.stack([np.interp(target, s, closed[:, 0]),
                     np.interp(target, s, closed[:, 1])], axis=1)


def compute_normals(pts):
    nxt = np.roll(pts, -1, axis=0)
    prv = np.roll(pts, 1, axis=0)
    tangent = nxt - prv
    norm = np.linalg.norm(tangent, axis=1, keepdims=True)
    norm[norm < 1e-9] = 1e-9
    tangent = tangent / norm
    normal = np.stack([-tangent[:, 1], tangent[:, 0]], axis=1)
    return tangent, normal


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
    return dtheta / ds, ds, heading


def velocity_profile(kappa, ds, v_max, a_lat_max, a_long_max, v_floor, yaw_rate_max):
    kappa_abs = np.abs(kappa) + 1e-6
    v = np.minimum(np.minimum(np.sqrt(a_lat_max / kappa_abs), yaw_rate_max / kappa_abs), v_max)
    n = len(v)
    for _ in range(4):
        for i in range(n):
            ip = (i - 1) % n
            v[i] = min(v[i], math.sqrt(v[ip] ** 2 + 2.0 * a_long_max * ds[i]))
    for _ in range(4):
        for i in range(n - 1, -1, -1):
            inx = (i + 1) % n
            v[i] = min(v[i], math.sqrt(v[inx] ** 2 + 2.0 * a_long_max * ds[i]))
    return np.maximum(v, v_floor)


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def snap_to_ridge(field, start_xy, radius=1.5):
    h, w = field.shape
    px, py = world_to_pixel(start_xy[0], start_xy[1], h, field.resolution, field.origin)
    rad = int(round(radius / field.resolution))
    ix0, ix1 = max(int(px) - rad, 0), min(int(px) + rad + 1, w)
    iy0, iy1 = max(int(py) - rad, 0), min(int(py) + rad + 1, h)
    sub = field.clear[iy0:iy1, ix0:ix1]
    if sub.size == 0 or sub.max() <= 0.0:
        return None
    j, i = np.unravel_index(int(sub.argmax()), sub.shape)
    return pixel_to_world(ix0 + i, iy0 + j, h, field.resolution, field.origin)


def trace_centerline_ridge(field, start_xy, start_yaw, step=0.12, lateral_limit=2.5,
                           max_steps=3000, close_radius=1.0, min_length=8.0,
                           max_turn=0.30, log=print):
    start = snap_to_ridge(field, start_xy)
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
            log('ridge seed: %s, closing at nearest return (%.2f m)' % (reason, bd))
            return np.array(pts[:bi + 1])
        log('ridge seed: %s after %.1f m' % (reason, travelled))
        return None

    for _ in range(max_steps):
        nxt = p + d * step
        if not field.is_free(nxt[0], nxt[1]):
            turned = False
            for ang in (0.12, -0.12, 0.25, -0.25, 0.4, -0.4, 0.6, -0.6, 0.9, -0.9):
                c, s = math.cos(ang), math.sin(ang)
                dd = np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])
                cand = p + dd * step
                if field.is_free(cand[0], cand[1]):
                    d, nxt, turned = dd, cand, True
                    break
            if not turned:
                return finish('dead end')
        nvec = np.array([-d[1], d[0]])
        ll = ray_free_len(field, nxt[0], nxt[1], nvec[0], nvec[1], lateral_limit)
        rr = ray_free_len(field, nxt[0], nxt[1], -nvec[0], -nvec[1], lateral_limit)
        if ll + rr < lateral_limit * 1.9:
            shift = max(-0.4, min(0.4, 0.5 * (ll - rr)))
            cand = nxt + nvec * shift
            if field.is_free(cand[0], cand[1]):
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
                log('ridge seed: closed loop, %d points, %.2f m' % (len(out), travelled))
                return out
    return finish('did not close')


def ridge_seed(free_mask, resolution, origin, start_xy, start_yaw, log=print):
    best = None
    for erode_m in (0.22, 0.16, 0.10, 0.04, 0.0):
        mask = erode_disk(free_mask, erode_m, resolution) if erode_m > 0.0 \
            else np.asarray(free_mask, dtype=bool)
        mask = corridor_mask(mask, resolution, origin, 0.0, start_xy)
        field = WallField(mask, resolution, origin, max_dist=3.0)
        got = trace_centerline_ridge(field, start_xy, start_yaw, log=lambda m: None)
        if got is None:
            continue
        length = float(np.linalg.norm(np.diff(got, axis=0), axis=1).sum())
        log('ridge seed: erode %.2f m closed at %.2f m, %d points' % (erode_m, length, len(got)))
        if best is None or length < best[0]:
            best = (length, got)
    if best is None:
        log('ridge seed: no erosion level produced a closed loop')
        return None
    log('ridge seed: using loop of %.2f m' % best[0])
    return best[1]


def traj_seed(path, field, log=print):
    if not path or not os.path.isfile(path):
        log('trajectory seed: no recording at %s' % path)
        return None
    try:
        pts = np.load(path)
    except Exception as exc:
        log('trajectory seed: cannot read %s: %s' % (path, exc))
        return None
    pts = np.asarray(pts, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] < 2 or len(pts) < 20:
        log('trajectory seed: unusable recording, shape %s' % (pts.shape,))
        return None
    pts = pts[:, :2]
    keep = [0]
    for i in range(1, len(pts)):
        if float(np.hypot(*(pts[i] - pts[keep[-1]]))) >= 0.02:
            keep.append(i)
    pts = pts[keep]
    if len(pts) < 20:
        log('trajectory seed: too few distinct points')
        return None
    step = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(step)])
    back = np.hypot(pts[:, 0] - pts[0, 0], pts[:, 1] - pts[0, 1])
    left = np.where(cum > 10.0)[0]
    if len(left):
        near = left[back[left] < 1.5]
        if len(near):
            cut = int(near[0])
            tail = cum[cut] + np.abs(back[cut:] - back[cut])
            hold = np.where(back[cut:] < back[cut])[0]
            if len(hold):
                cut = cut + int(hold[int(np.argmin(back[cut:][hold]))])
            if cut > 20 and cum[-1] > cum[cut] + 0.3:
                log('trajectory seed: recording runs %.2f m past the lap closure, '
                    'truncating at %.2f m (was %.2f m)'
                    % (cum[-1] - cum[cut], cum[cut], cum[-1]))
                pts = pts[:cut + 1]
    length = float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())
    gap = float(np.hypot(*(pts[-1] - pts[0])))
    if length < 8.0:
        log('trajectory seed: lap too short (%.2f m)' % length)
        return None
    if gap > 3.0:
        log('trajectory seed: lap not closed, start/end %.2f m apart' % gap)
        return None
    inside = float(np.mean([field.is_free(x, y) for x, y in pts]))
    log('trajectory seed: %d points, %.2f m, closure gap %.2f m, %.0f%% inside the mapped corridor'
        % (len(pts), length, gap, 100.0 * inside))
    if inside < 0.5:
        log('trajectory seed: recording does not match the map, rejected')
        return None
    return pts


def extract_centerline(free_mask, field, resolution, origin, n_angles=360):
    h, w = free_mask.shape
    ys, xs = np.nonzero(free_mask)
    if len(xs) == 0:
        return np.zeros((0, 2))
    cx_px, cy_px = xs.mean(), ys.mean()
    step = resolution * 0.5
    n_steps = int(math.hypot(w, h) * resolution / step)
    r = np.arange(1, n_steps + 1) * step
    points = []
    for i in range(n_angles):
        theta = 2.0 * math.pi * i / n_angles
        px = cx_px + (r / resolution) * math.cos(theta)
        py = cy_px - (r / resolution) * math.sin(theta)
        inside = (px >= 0) & (px < w) & (py >= 0) & (py < h)
        if not np.any(inside):
            continue
        hits = np.zeros(len(r), dtype=bool)
        hits[inside] = sample_mask(free_mask, px[inside], py[inside])
        vals = np.zeros(len(r))
        vals[inside] = sample_field(field.clear, px[inside], py[inside])
        best_peak, best_idx, k = -1.0, -1, 0
        while k < len(r):
            if hits[k]:
                j = k
                while j < len(r) and hits[j]:
                    j += 1
                seg = vals[k:j]
                if seg.max() > best_peak:
                    best_peak = seg.max()
                    best_idx = k + int(seg.argmax())
                k = j
            else:
                k += 1
        if best_idx < 0:
            continue
        wx, wy = pixel_to_world(px[best_idx], py[best_idx], h, resolution, origin)
        points.append((theta, wx, wy))
    points.sort(key=lambda t: t[0])
    return np.array([[p[1], p[2]] for p in points]) if points else np.zeros((0, 2))


def optimize_raceline(pts, normals, left_bound, right_bound, margin, iterations, step_size):
    offset = np.zeros(len(pts))
    lo = np.minimum(0.0, -(right_bound - margin))
    hi = np.maximum(0.0, left_bound - margin)
    for _ in range(iterations):
        cur = pts + normals * offset[:, None]
        lap = 0.5 * (np.roll(cur, 1, axis=0) + np.roll(cur, -1, axis=0)) - cur
        offset = np.clip(offset + step_size * np.einsum('ij,ij->i', lap, normals), lo, hi)
    return pts + normals * offset[:, None]


def project_offsets(field, center, nrm, off, need):
    lo = np.zeros_like(off)
    hi = off.copy()
    ok = field.clearance_pts(center + nrm * hi[:, None]) >= need
    for _ in range(14):
        mid = 0.5 * (lo + hi)
        good = field.clearance_pts(center + nrm * mid[:, None]) >= need
        lo = np.where(good, mid, lo)
        hi = np.where(good, hi, mid)
    return np.where(ok, off, lo)


def optimize_smooth(field, center, nrm, margin, iters, step, buffer=0.05, rounds=40, win=9,
                    floor=0.0):
    base = field.clearance_pts(center)
    if floor > 0.0:
        base = np.maximum(base, floor)
    need = np.minimum(margin, base)
    need_b = np.minimum(margin + buffer, base)
    off = np.zeros(len(center))
    for _ in range(iters):
        cur = center + nrm * off[:, None]
        lap = 0.5 * (np.roll(cur, 1, axis=0) + np.roll(cur, -1, axis=0)) - cur
        off = project_offsets(field, center, nrm,
                              off + step * np.einsum('ij,ij->i', lap, nrm), need_b)
    for _ in range(rounds):
        off = project_offsets(field, center, nrm, smooth_circ(off, win), need_b)
    off = project_offsets(field, center, nrm, smooth_circ(off, win), need)
    return center + nrm * off[:, None]


def cap_curvature(field, pts, cap, rounds, floor=0.24, allow=0.06, log=print):
    if cap <= 0.0 or rounds <= 0:
        return pts
    p = pts.copy()
    n = len(p)
    k0, _, _ = path_curvature(p)
    n_before = int((np.abs(k0) > cap).sum())
    max_before = float(np.abs(k0).max())
    if n_before == 0:
        return pts
    clr0 = field.clearance_pts(p)
    lim = np.minimum(np.maximum(clr0 - float(allow), float(floor)), clr0)
    best_p, best_key = p.copy(), (max_before, n_before)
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
            rej = field.clearance_pts(cand) < lim
            cand[rej] = p[rej]
            if np.allclose(cand, p):
                break
            p = cand
        if best_key[1] == 0:
            break
    p = best_p
    k, _, _ = path_curvature(p)
    max_after = float(np.abs(k).max())
    if max_after > max_before * 1.001:
        log('curvature cap %.2f: no improvement (%.2f -> %.2f), keeping the original path'
            % (cap, max_before, max_after))
        return pts
    log('curvature cap %.2f: over-limit points %d -> %d, max |kappa| %.3f'
        % (cap, n_before, int((np.abs(k) > cap).sum()), max_after))
    return p


def body_outline(x, y, yaw, body_x, body_y, n=10):
    hx, hy = body_x / 2.0, body_y / 2.0
    c, sn = math.cos(yaw), math.sin(yaw)
    e = []
    for t in np.linspace(-hx, hx, n):
        e += [(t, -hy), (t, hy)]
    for t in np.linspace(-hy, hy, n):
        e += [(-hx, t), (hx, t)]
    p = np.array(e)
    return np.stack([x + c * p[:, 0] - sn * p[:, 1], y + sn * p[:, 0] + c * p[:, 1]], axis=1)


def body_clearances(field, pts, headings, body_x, body_y):
    out = np.empty(len(pts))
    for i in range(len(pts)):
        poly = body_outline(pts[i, 0], pts[i, 1], headings[i], body_x, body_y)
        out[i] = float(field.clearance_pts(poly).min())
    return out


def score_candidate(field, pts, headings, kappa, ds, speed, cap, normals, free_mask,
                    body_x, body_y):
    bc = body_clearances(field, pts, headings, body_x, body_y)
    est = float((ds / np.maximum(speed, 1e-3)).sum())
    off_c = 0.0
    if normals is not None:
        lb, rb = track_bounds(pts, normals, free_mask, field.resolution, field.origin,
                              max_width=2.0, step=0.02)
        off_c = float(np.abs(0.5 * (np.asarray(lb) - np.asarray(rb))).mean())
    return {
        'minclr': float(bc.min()),
        'n_lt08': int((bc < 0.08).sum()),
        'maxk': float(np.abs(kappa).max()),
        'n_overk': int((np.abs(kappa) > cap).sum()),
        'length': float(ds.sum()),
        'est': est,
        'offc': off_c,
        'pathclr': float(field.clearance_pts(pts).min()),
    }


def candidate_fails(sc, limits):
    out = []
    ref = float(limits.get('length_ref', 0.0))
    if ref > 0.0:
        lo = ref * float(limits.get('length_ratio_min', 0.85))
        hi = ref * float(limits.get('length_ratio_max', 1.20))
        if not (lo <= sc['length'] <= hi):
            out.append('length %.2f m outside %.2f-%.2f m (%.0f-%.0f%% of the %.2f m mapping lap)'
                       % (sc['length'], lo, hi,
                          100 * float(limits.get('length_ratio_min', 0.85)),
                          100 * float(limits.get('length_ratio_max', 1.20)), ref))
    steer_cap = float(limits.get('kappa_steer_cap', 2.16))
    if sc['maxk'] > steer_cap:
        out.append('max |kappa| %.2f over the steering limit %.2f' % (sc['maxk'], steer_cap))
    if sc['minclr'] < float(limits.get('body_clear_min', 0.07)):
        out.append('body clearance %.4f m under %.2f m'
                   % (sc['minclr'], float(limits.get('body_clear_min', 0.07))))
    if sc['pathclr'] < float(limits.get('path_clear_min', 0.15)):
        out.append('path wall clearance %.3f m under %.2f m'
                   % (sc['pathclr'], float(limits.get('path_clear_min', 0.15))))
    return out


def candidate_rank(sc, w_center=0.0):
    bad_k = 1 if sc['maxk'] > 8.0 else 0
    return (bad_k, -min(sc['minclr'], 0.12), w_center * sc.get('offc', 0.0),
            min(sc['maxk'], 8.0) / 8.0 * 0.02, sc['est'] * 0.001)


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



def save_global_path(data, meta, npz_path):
    out = {}
    for k, v in data.items():
        out[k] = np.asarray(v)
    for k, v in meta.items():
        out['meta_' + k] = np.asarray(str(v))
    np.savez_compressed(npz_path, **out)


def load_global_path(npz_path):
    z = np.load(npz_path, allow_pickle=False)
    data = {k: z[k] for k in z.files if not k.startswith('meta_')}
    meta = {k[5:]: str(z[k]) for k in z.files if k.startswith('meta_')}
    return data, meta


def path_meta(map_yaml, map_image, extra=None):
    meta = {
        'created': time.strftime('%Y-%m-%dT%H:%M:%S'),
        'created_epoch': '%.0f' % time.time(),
        'geometry_version': 'cell-centres-v1',
        'map_yaml': os.path.abspath(map_yaml),
        'map_image': os.path.abspath(map_image),
        'map_sha256': file_sha256(map_image),
        'map_yaml_sha256': file_sha256(map_yaml),
    }
    if extra:
        meta.update({k: str(v) for k, v in extra.items()})
    return meta


def se2_inverse(p):
    x, y, th = p
    c, s = math.cos(th), math.sin(th)
    return [-(c * x + s * y), -(-s * x + c * y), wrap(-th)]


def se2_compose(a, b):
    ax, ay, ath = a
    bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    return [ax + c * bx - s * by, ay + s * bx + c * by, wrap(ath + bth)]


def se2_apply(t, p):
    return se2_compose(t, [p[0], p[1], p[2] if len(p) > 2 else 0.0])


def map_ray_lengths(field, ox, oy, angles, max_dist, step=0.025):
    angles = np.asarray(angles, dtype=np.float64)
    n = max(1, int(math.ceil(max_dist / step)))
    d = (np.arange(1, n + 1) * step)[None, :]
    ca = np.cos(angles)[:, None]
    sa = np.sin(angles)[:, None]
    wx = ox + ca * d
    wy = oy + sa * d
    h, w = field.shape
    px, py = world_to_pixel(wx, wy, h, field.resolution, field.origin)
    ix = np.round(px).astype(np.int64)
    iy = np.round(py).astype(np.int64)
    inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    np.clip(ix, 0, w - 1, out=ix)
    np.clip(iy, 0, h - 1, out=iy)
    blocked = (~field.free[iy, ix]) | ~inside
    first = np.where(blocked.any(axis=1), blocked.argmax(axis=1), n - 1)
    return (first + 1) * step
