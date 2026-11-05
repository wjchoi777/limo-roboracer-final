#!/usr/bin/env python3
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import racelib as rl


class ScanAligner:
    def __init__(self, field, cfg):
        self.field = field
        a = cfg or {}
        self.enable = bool(a.get('enable', True))
        self.trans_range = float(a.get('trans_range_m', 0.15))
        self.rot_range = float(a.get('rot_range_rad', 0.0873))
        self.coarse_trans = float(a.get('coarse_trans_m', 0.05))
        self.coarse_rot = float(a.get('coarse_rot_rad', 0.0291))
        self.fine_steps = int(a.get('fine_steps', 3))
        self.wall_band = float(a.get('wall_band_m', 0.30))
        self.min_points = int(a.get('min_points', 40))
        self.max_points = int(a.get('max_points', 200))
        self.quality_floor = float(a.get('quality_floor', 0.25))
        self.inside = rl.edt_m(~field.free, field.resolution,
                               max(2.0 * self.wall_band, 0.4))
        self.last = {'dx': 0.0, 'dy': 0.0, 'dyaw': 0.0, 'quality': 0.0,
                     'points': 0, 'applied': False}

    def _boundary_abs(self, x, y):
        h = self.field.shape[0]
        px, py = rl.world_to_pixel(np.asarray(x), np.asarray(y), h,
                                   self.field.resolution, self.field.origin)
        out = self.field.clearance(x, y) - rl.sample_field(self.inside, px, py)
        return np.abs(out)

    def _cost(self, pts, dx, dy, dyaw, cx, cy):
        c, s = math.cos(dyaw), math.sin(dyaw)
        rx = cx + c * (pts[:, 0] - cx) - s * (pts[:, 1] - cy) + dx
        ry = cy + s * (pts[:, 0] - cx) + c * (pts[:, 1] - cy) + dy
        return float(np.mean(np.minimum(self._boundary_abs(rx, ry), self.wall_band)))

    def align(self, pts, origin_xy):
        n = len(pts)
        self.last = {'dx': 0.0, 'dy': 0.0, 'dyaw': 0.0, 'quality': 0.0,
                     'points': 0, 'applied': False}
        if not self.enable or n < self.min_points:
            return 0.0, 0.0, 0.0, 0.0
        clr0 = self._boundary_abs(pts[:, 0], pts[:, 1])
        wall = np.where(clr0 < self.wall_band)[0]
        if len(wall) < self.min_points:
            return 0.0, 0.0, 0.0, 0.0
        if len(wall) > self.max_points:
            wall = wall[np.linspace(0, len(wall) - 1, self.max_points).astype(int)]
        sel = pts[wall]
        cx, cy = float(origin_xy[0]), float(origin_xy[1])
        best = (self._cost(sel, 0.0, 0.0, 0.0, cx, cy), 0.0, 0.0, 0.0)
        base = best[0]
        tr, rr = self.trans_range, self.rot_range
        st, sr = self.coarse_trans, self.coarse_rot
        for _ in range(self.fine_steps):
            txs = np.arange(-tr, tr + 1e-9, st)
            tys = np.arange(-tr, tr + 1e-9, st)
            trs = np.arange(-rr, rr + 1e-9, sr) if sr > 0 else np.array([0.0])
            c0 = best
            for dyaw in trs:
                for dx in txs:
                    for dy in tys:
                        ddx, ddy, ddr = c0[1] + dx, c0[2] + dy, c0[3] + dyaw
                        if abs(ddx) > self.trans_range or abs(ddy) > self.trans_range:
                            continue
                        if abs(ddr) > self.rot_range:
                            continue
                        c = self._cost(sel, ddx, ddy, ddr, cx, cy)
                        if c < best[0]:
                            best = (c, ddx, ddy, ddr)
            tr, st = st, st * 0.5
            rr, sr = sr, sr * 0.5
            if st < 0.004:
                break
        cost, dx, dy, dyaw = best
        quality = 0.0 if base <= 1e-9 else max(0.0, 1.0 - cost / base)
        applied = quality >= self.quality_floor
        self.last = {'dx': dx, 'dy': dy, 'dyaw': dyaw, 'quality': quality,
                     'points': int(len(sel)), 'applied': bool(applied),
                     'cost': cost, 'cost0': base}
        if not applied:
            return 0.0, 0.0, 0.0, quality
        return dx, dy, dyaw, quality


def apply_correction(pts, dx, dy, dyaw, cx, cy):
    if dx == 0.0 and dy == 0.0 and dyaw == 0.0:
        return pts
    c, s = math.cos(dyaw), math.sin(dyaw)
    rx = cx + c * (pts[:, 0] - cx) - s * (pts[:, 1] - cy) + dx
    ry = cy + s * (pts[:, 0] - cx) + c * (pts[:, 1] - cy) + dy
    return np.stack([rx, ry], axis=1)


def wall_threshold(dist, base_m, yaw_sigma_rad, extra_m=0.0, cap_m=1.0):
    return np.minimum(base_m + np.asarray(dist) * math.tan(max(yaw_sigma_rad, 0.0)) + extra_m,
                      cap_m)


def detect_range(v, cfg, v_max):
    c = cfg or {}
    stop = float(v) ** 2 / (2.0 * max(float(c.get('decel_mps2', 1.2)), 1e-3))
    return float(min(max(stop + float(c.get('entry_m', 2.0)) + float(c.get('pad_m', 0.6)),
                         float(c.get('min_m', 1.5))),
                     float(c.get('max_m', 4.0))))


def cluster_points(pts, cell_m, link_cells=1, min_points=2):
    if len(pts) == 0:
        return []
    keys = np.round(np.asarray(pts, dtype=np.float64) / cell_m).astype(np.int64)
    uniq, inv = np.unique(keys, axis=0, return_inverse=True)
    lookup = {(int(a), int(b)): i for i, (a, b) in enumerate(uniq)}
    parent = list(range(len(uniq)))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[max(ra, rb)] = min(ra, rb)

    for i, (a, b) in enumerate(uniq):
        for da in range(-link_cells, link_cells + 1):
            for db in range(-link_cells, link_cells + 1):
                if da == 0 and db == 0:
                    continue
                j = lookup.get((int(a) + da, int(b) + db))
                if j is not None:
                    union(i, j)
    groups = {}
    for i in range(len(uniq)):
        groups.setdefault(find(i), []).append(i)
    out = []
    for members in groups.values():
        mask = np.isin(inv, members)
        p = np.asarray(pts)[mask]
        if len(p) < min_points:
            continue
        out.append({
            'points': p,
            'centre': np.array([p[:, 0].mean(), p[:, 1].mean()]),
            'lo': np.array([p[:, 0].min(), p[:, 1].min()]),
            'hi': np.array([p[:, 0].max(), p[:, 1].max()]),
            'n': int(len(p)),
        })
    out.sort(key=lambda c: -c['n'])
    return out


class Track:
    _next_id = 1

    def __init__(self, cluster, t, cfg):
        self.id = Track._next_id
        Track._next_id += 1
        self.x = np.array([cluster['centre'][0], cluster['centre'][1], 0.0, 0.0])
        q = float(cfg.get('init_pos_var', 0.02))
        self.P = np.diag([q, q, float(cfg.get('init_vel_var', 0.25)),
                          float(cfg.get('init_vel_var', 0.25))])
        self.size = cluster['hi'] - cluster['lo']
        self.n_points = cluster['n']
        self.t_first = t
        self.t_last = t
        self.hits = 1
        self.misses = 0
        self.confirmed = False
        self.static = True
        self.slow_since = t
        self.speed = 0.0
        self.kind = 'unknown'
        self.origin = np.array([cluster['centre'][0], cluster['centre'][1]])
        self.displacement = 0.0

    def predict(self, dt, cfg):
        F = np.array([[1.0, 0.0, dt, 0.0],
                      [0.0, 1.0, 0.0, dt],
                      [0.0, 0.0, 1.0, 0.0],
                      [0.0, 0.0, 0.0, 1.0]])
        a = float(cfg.get('accel_sigma', 0.8))
        q = a * a
        dt2 = dt * dt
        Q = q * np.array([[dt2 * dt2 / 4.0, 0.0, dt2 * dt / 2.0, 0.0],
                          [0.0, dt2 * dt2 / 4.0, 0.0, dt2 * dt / 2.0],
                          [dt2 * dt / 2.0, 0.0, dt2, 0.0],
                          [0.0, dt2 * dt / 2.0, 0.0, dt2]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, cluster, t, cfg):
        z = np.asarray(cluster['centre'], dtype=np.float64)
        H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])
        r = float(cfg.get('meas_sigma', 0.06)) ** 2
        R = np.diag([r, r])
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ H) @ self.P
        self.size = np.maximum(0.7 * self.size, cluster['hi'] - cluster['lo'])
        self.n_points = cluster['n']
        self.t_last = t
        self.hits += 1
        self.misses = 0
        self.speed = float(math.hypot(self.x[2], self.x[3]))
        if self.hits >= int(cfg.get('confirm_hits', 3)):
            self.confirmed = True
        self.displacement = float(math.hypot(self.x[0] - self.origin[0],
                                             self.x[1] - self.origin[1]))
        moving = (self.speed >= float(cfg.get('dynamic_speed', 0.1))
                  and self.displacement > float(cfg.get('static_disp_max_m', 0.30)))
        if moving:
            self.slow_since = None
            if self.hits >= int(cfg.get('dynamic_hits', 4)):
                self.static = False
        else:
            if self.slow_since is None:
                self.slow_since = t
            if t - self.slow_since >= float(cfg.get('static_hold_s', 0.6)):
                self.static = True
        big = max(self.size[0], self.size[1])
        if big >= float(cfg.get('rival_size_m', 0.55)):
            self.kind = 'rival-sized'
        elif big <= float(cfg.get('obstacle_size_max_m', 0.5)):
            self.kind = 'obstacle-sized'
        else:
            self.kind = 'unknown'

    def pos(self):
        return np.array([self.x[0], self.x[1]])

    def vel(self):
        return np.array([self.x[2], self.x[3]])

    def predict_at(self, dt):
        return self.pos() + self.vel() * dt

    def radius(self):
        return 0.5 * float(math.hypot(self.size[0], self.size[1]))

    def as_dict(self):
        return {'id': self.id, 'displacement': self.displacement,
                'x': float(self.x[0]), 'y': float(self.x[1]),
                'vx': float(self.x[2]), 'vy': float(self.x[3]),
                'speed': self.speed, 'static': bool(self.static),
                'confirmed': bool(self.confirmed), 'hits': self.hits,
                'size': [float(self.size[0]), float(self.size[1])],
                'kind': self.kind}


class Tracker:
    def __init__(self, cfg):
        self.cfg = cfg or {}
        self.tracks = []
        self.t_last = None

    def step(self, clusters, t):
        dt = 0.1 if self.t_last is None else max(1e-3, t - self.t_last)
        self.t_last = t
        for tr in self.tracks:
            tr.predict(dt, self.cfg)
        gate = float(self.cfg.get('gate_m', 0.5))
        used = set()
        if self.tracks and clusters:
            cost = np.zeros((len(self.tracks), len(clusters)))
            for i, tr in enumerate(self.tracks):
                p = tr.pos()
                for j, c in enumerate(clusters):
                    cost[i, j] = math.hypot(c['centre'][0] - p[0], c['centre'][1] - p[1])
            order = np.dstack(np.unravel_index(np.argsort(cost, axis=None), cost.shape))[0]
            taken_t = set()
            for i, j in order:
                if cost[i, j] > gate:
                    break
                if i in taken_t or j in used:
                    continue
                self.tracks[i].update(clusters[j], t, self.cfg)
                taken_t.add(int(i))
                used.add(int(j))
        for j, c in enumerate(clusters):
            if j in used:
                continue
            self.tracks.append(Track(c, t, self.cfg))
        keep = []
        for tr in self.tracks:
            if tr.t_last < t - 1e-9:
                tr.misses += 1
            age = t - tr.t_last
            if tr.static:
                limit = float(self.cfg.get('static_forget_s', 25.0))
            else:
                limit = float(self.cfg.get('dynamic_forget_s', 0.8))
            if not tr.confirmed:
                limit = min(limit, float(self.cfg.get('tentative_forget_s', 0.5)))
            if age <= limit:
                keep.append(tr)
        self.tracks = keep
        return self.tracks

    def confirmed_tracks(self):
        return [t for t in self.tracks if t.confirmed]

    def static_points(self, t, fresh_only_s=None):
        out = []
        for tr in self.tracks:
            if not tr.confirmed or not tr.static:
                continue
            if fresh_only_s is not None and (t - tr.t_last) > fresh_only_s:
                continue
            out.append(tr)
        return out


def footprint(x, y, yaw, length, width, n_side=5):
    hx, hy = 0.5 * length, 0.5 * width
    xs = np.linspace(-hx, hx, n_side)
    ys = np.linspace(-hy, hy, n_side)
    pts = []
    for a in xs:
        pts += [(a, -hy), (a, hy)]
    for b in ys:
        pts += [(-hx, b), (hx, b)]
    p = np.array(pts)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * p[:, 0] - s * p[:, 1],
                     y + s * p[:, 0] + c * p[:, 1]], axis=1)


def footprint_obstacle_distance(fp, obs_pts):
    if len(obs_pts) == 0:
        return float('inf')
    d = np.sqrt(((fp[:, None, :] - np.asarray(obs_pts)[None, :, :]) ** 2).sum(axis=2))
    return float(d.min())


def box_outline(cx, cy, sx, sy, yaw=0.0, n=14):
    hx, hy = sx / 2.0, sy / 2.0
    pts = []
    for t in np.linspace(-hx, hx, n):
        pts += [(t, -hy), (t, hy)]
    for t in np.linspace(-hy, hy, n):
        pts += [(-hx, t), (hx, t)]
    p = np.array(pts)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([cx + c * p[:, 0] - s * p[:, 1],
                     cy + s * p[:, 0] + c * p[:, 1]], axis=1)


def footprint_box_distance(fp, cx, cy, sx, sy, yaw=0.0):
    c, s = math.cos(-yaw), math.sin(-yaw)
    lx = c * (fp[:, 0] - cx) - s * (fp[:, 1] - cy)
    ly = s * (fp[:, 0] - cx) + c * (fp[:, 1] - cy)
    dx = np.maximum(np.abs(lx) - sx / 2.0, 0.0)
    dy = np.maximum(np.abs(ly) - sy / 2.0, 0.0)
    d1 = float(np.sqrt(dx ** 2 + dy ** 2).min())
    bo = box_outline(cx, cy, sx, sy, yaw)
    d2 = float(np.sqrt(((bo[:, None, :] - fp[None, :, :]) ** 2).sum(axis=2)).min())
    inside = bool(np.any((np.abs(lx) <= sx / 2.0) & (np.abs(ly) <= sy / 2.0)))
    return 0.0 if inside else min(d1, d2)


class AvoidPlanner:
    def __init__(self, field, path, cfg, body):
        self.field = field
        self.path_xy = path['path_xy']
        self.normals = path['path_normals']
        self.left_b = path['left_b']
        self.right_b = path['right_b']
        self.heading = path['path_heading']
        self.n = len(self.path_xy)
        self.mean_ds = float(path['path_ds'].sum()) / self.n
        c = cfg or {}
        self.obs_clear_min = float(c.get('obs_clear_min_m', 0.12))
        self.wall_clear_min = float(c.get('wall_clear_min_m', 0.05))
        self.obs_clear_want = float(c.get('obs_clear_want_m', 0.22))
        self.offset_step = float(c.get('offset_step_m', 0.04))
        self.ramp_in_m = float(c.get('ramp_in_m', 2.0))
        self.ramp_out_m = float(c.get('ramp_out_m', 1.2))
        self.join_gap_m = float(c.get('join_gap_m', 1.2))
        self.speed_min = float(c.get('speed_min_mps', 0.3))
        self.speed_clear_ref = float(c.get('speed_clear_ref_m', 0.25))
        self.check_stride = int(c.get('check_stride', 2))
        self.pad_m = float(c.get('segment_pad_m', 0.35))
        self.length = float(body['length'])
        self.width = float(body['width'])
        self.half_width = 0.5 * self.width

    def _segment(self, idxs, obs_pts):
        if len(obs_pts) == 0:
            return None
        win = self.path_xy[idxs]
        d2 = ((np.asarray(obs_pts)[:, None, :] - win[None, :, :]) ** 2).sum(axis=2)
        j = np.argmin(d2, axis=1)
        dist = np.sqrt(d2[np.arange(len(obs_pts)), j])
        near = dist < (self.half_width + self.obs_clear_min + self.pad_m)
        if not np.any(near):
            return None
        return j[near], np.asarray(obs_pts)[near]

    def _clear_for_offset(self, idxs, offset_profile, obs_pts):
        worst_obs = float('inf')
        worst_wall = float('inf')
        for k in range(0, len(idxs), self.check_stride):
            i = idxs[k]
            o = offset_profile[k]
            x = self.path_xy[i, 0] + self.normals[i, 0] * o
            y = self.path_xy[i, 1] + self.normals[i, 1] * o
            fp = footprint(x, y, float(self.heading[i]), self.length, self.width)
            wall = float(self.field.clearance_pts(fp).min())
            if wall < worst_wall:
                worst_wall = wall
            if len(obs_pts):
                do = footprint_obstacle_distance(fp, obs_pts)
                if do < worst_obs:
                    worst_obs = do
        return worst_obs, worst_wall

    def _profile(self, n_idx, ja, jb, value, ramp_in_pts, ramp_out_pts):
        k = np.arange(n_idx)
        w = np.zeros(n_idx)
        w[(k >= ja) & (k <= jb)] = 1.0
        mi = (k < ja) & (k > ja - ramp_in_pts)
        if ramp_in_pts > 0:
            w[mi] = 0.5 - 0.5 * np.cos(np.pi * (k[mi] - (ja - ramp_in_pts)) / ramp_in_pts)
        mo = (k > jb) & (k < jb + ramp_out_pts)
        if ramp_out_pts > 0:
            w[mo] = 0.5 + 0.5 * np.cos(np.pi * (k[mo] - jb) / ramp_out_pts)
        return w * value

    def plan(self, start_idx, n_ahead, n_back, obs_pts, prev_offset, speed_max):
        idxs = (start_idx + np.arange(-n_back, n_ahead)) % self.n
        off = np.zeros(len(idxs))
        cap = np.full(len(idxs), speed_max)
        info = []
        seg = self._segment(idxs, obs_pts)
        if seg is None:
            return idxs, off, cap, info
        j, pts = seg
        order = np.argsort(j)
        j = j[order]
        gap_pts = max(2, int(round(self.join_gap_m / self.mean_ds)))
        cuts = np.where(np.diff(j) > gap_pts)[0] + 1
        groups = np.split(np.arange(len(j)), cuts)
        ramp_in_pts = max(2, int(round(self.ramp_in_m / self.mean_ds)))
        ramp_out_pts = max(2, int(round(self.ramp_out_m / self.mean_ds)))
        for g in groups:
            if len(g) == 0:
                continue
            ja, jb = int(j[g].min()), int(j[g].max())
            ja = max(ja, 1)
            jb = min(jb, len(idxs) - 2)
            if jb < ja:
                continue
            room_l = float((self.left_b[idxs[ja:jb + 1]]).min())
            room_r = float((self.right_b[idxs[ja:jb + 1]]).min())
            hi_off = max(room_l - self.half_width - self.wall_clear_min, 0.0)
            lo_off = -max(room_r - self.half_width - self.wall_clear_min, 0.0)
            prev = float(np.mean(prev_offset[idxs[ja:jb + 1]]))
            best = None
            for sign, name, limit in ((1.0, 'left', hi_off), (-1.0, 'right', lo_off)):
                mag_limit = abs(limit)
                if mag_limit < 1e-6:
                    continue
                mags = np.arange(0.0, mag_limit + 1e-9, self.offset_step)
                if len(mags) == 0 or mags[-1] < mag_limit - 1e-9:
                    mags = np.append(mags, mag_limit)
                for m in mags:
                    value = sign * m
                    prof = self._profile(len(idxs), ja, jb, value, ramp_in_pts, ramp_out_pts)
                    do, dw = self._clear_for_offset(idxs, prof, pts)
                    if do >= self.obs_clear_min and dw >= self.wall_clear_min:
                        score = (min(do, self.obs_clear_want), -abs(m))
                        cand = {'side': name, 'offset': value, 'obs_clear': do,
                                'wall_clear': dw, 'profile': prof, 'score': score,
                                'feasible': True}
                        if best is None or score > best['score']:
                            best = cand
                        if do >= self.obs_clear_want:
                            break
            if best is None:
                fallback = None
                for sign, name, limit in ((1.0, 'left', hi_off), (-1.0, 'right', lo_off)):
                    mag_limit = abs(limit)
                    mags = np.arange(0.0, mag_limit + 1e-9, self.offset_step)
                    if len(mags) == 0:
                        mags = np.array([0.0])
                    for m in mags:
                        value = sign * m
                        prof = self._profile(len(idxs), ja, jb, value, ramp_in_pts, ramp_out_pts)
                        do, dw = self._clear_for_offset(idxs, prof, pts)
                        score = (do + min(dw, self.wall_clear_min), -abs(m))
                        cand = {'side': name, 'offset': value, 'obs_clear': do,
                                'wall_clear': dw, 'profile': prof, 'score': score,
                                'feasible': False}
                        if fallback is None or score > fallback['score']:
                            fallback = cand
                best = fallback
            if best is None:
                continue
            if abs(prev) > 0.05 and best['feasible']:
                same = 1.0 if (best['offset'] * prev) >= 0 else -1.0
                if same < 0 and best['obs_clear'] < self.obs_clear_want:
                    for sign, name, limit in ((1.0, 'left', hi_off), (-1.0, 'right', lo_off)):
                        if sign * prev <= 0:
                            continue
                        mag_limit = abs(limit)
                        mags = np.arange(0.0, mag_limit + 1e-9, self.offset_step)
                        for m in reversed(mags):
                            prof = self._profile(len(idxs), ja, jb, sign * m,
                                                 ramp_in_pts, ramp_out_pts)
                            do, dw = self._clear_for_offset(idxs, prof, pts)
                            if do >= self.obs_clear_min and dw >= self.wall_clear_min:
                                best = {'side': name, 'offset': sign * m, 'obs_clear': do,
                                        'wall_clear': dw, 'profile': prof,
                                        'score': (min(do, self.obs_clear_want), -m),
                                        'feasible': True}
                                break
                        break
            prof = best['profile']
            rep = np.abs(prof) > np.abs(off)
            off[rep] = prof[rep]
            frac = min(max(best['obs_clear'] / max(self.speed_clear_ref, 1e-3), 0.0), 1.0)
            seg_cap = self.speed_min + (speed_max - self.speed_min) * frac
            act = np.abs(prof) > 1e-6
            act[ja:jb + 1] = True
            cap[act] = np.minimum(cap[act], seg_cap)
            info.append({'idx_a': int(idxs[ja]), 'idx_b': int(idxs[jb]),
                         'side': best['side'], 'offset': float(best['offset']),
                         'obs_clear': float(best['obs_clear']),
                         'wall_clear': float(best['wall_clear']),
                         'feasible': bool(best['feasible']),
                         'speed_cap': float(seg_cap),
                         'room_l': room_l, 'room_r': room_r,
                         'n_points': int(len(g))})
        return idxs, off, cap, info


class DynamicGuard:
    def __init__(self, path, cfg, body):
        self.path_xy = path['path_xy']
        self.normals = path['path_normals']
        self.heading = path['path_heading']
        self.path_s = np.concatenate([[0.0], np.cumsum(path['path_ds'])])[:-1]
        self.n = len(self.path_xy)
        c = cfg or {}
        self.horizon_s = float(c.get('horizon_s', 2.0))
        self.horizon_lo_s = float(c.get('horizon_min_s', 1.5))
        self.dt = float(c.get('step_s', 0.25))
        self.clear_min = float(c.get('clear_min_m', 0.18))
        self.brake_clear_m = float(c.get('brake_clear_m', 0.35))
        self.follow_gap_s = float(c.get('follow_gap_s', 0.8))
        self.stop_hold_s = float(c.get('stop_hold_s', 4.0))
        self.creep_speed = float(c.get('creep_speed_mps', 0.1))
        self.slow_speed = float(c.get('slow_speed_mps', 0.35))
        self.same_dir_cos = float(c.get('same_dir_cos', 0.6))
        self.length = float(body['length'])
        self.width = float(body['width'])

    def _ego_poses(self, idx, v, offset_full):
        out = []
        t = 0.0
        s0 = self.path_s[idx]
        total = self.path_s[-1] + (self.path_s[-1] - self.path_s[-2])
        while t <= self.horizon_s + 1e-9:
            s = (s0 + max(v, 0.05) * t) % total
            i = int(np.searchsorted(self.path_s, s) % self.n)
            o = float(offset_full[i])
            x = self.path_xy[i, 0] + self.normals[i, 0] * o
            y = self.path_xy[i, 1] + self.normals[i, 1] * o
            out.append((t, x, y, float(self.heading[i])))
            t += self.dt
        return out

    def assess(self, idx, v, offset_full, tracks):
        res = {'conflict': False, 'min_clear': float('inf'), 'min_t': None,
               'track_id': None, 'kind': None, 'follow': False, 'action': 'none',
               'speed_cap': None, 'detail': []}
        dyn = [t for t in tracks if t.confirmed and not t.static]
        if not dyn:
            return res
        ego = self._ego_poses(idx, v, offset_full)
        for tr in dyn:
            vel = tr.vel()
            rad = max(tr.radius(), 0.10)
            worst = float('inf')
            worst_t = None
            for (t, x, y, yaw) in ego:
                if t < self.horizon_lo_s * 0.0:
                    continue
                p = tr.predict_at(t)
                fp = footprint(x, y, yaw, self.length, self.width, n_side=3)
                d = float(np.sqrt(((fp - p) ** 2).sum(axis=1)).min()) - rad
                if d < worst:
                    worst = d
                    worst_t = t
            heading_vec = np.array([math.cos(ego[0][3]), math.sin(ego[0][3])])
            sp = float(np.hypot(vel[0], vel[1]))
            same_dir = bool(sp > 1e-3 and float(np.dot(vel / sp, heading_vec)) >= self.same_dir_cos)
            res['detail'].append({'id': tr.id, 'clear': worst, 't': worst_t,
                                  'speed': sp, 'same_dir': same_dir, 'kind': tr.kind})
            if worst < res['min_clear']:
                res['min_clear'] = worst
                res['min_t'] = worst_t
                res['track_id'] = tr.id
                res['kind'] = tr.kind
                res['follow'] = same_dir
        if res['min_clear'] >= self.brake_clear_m:
            return res
        res['conflict'] = True
        if res['follow']:
            res['action'] = 'follow'
            tr = next((t for t in dyn if t.id == res['track_id']), None)
            if tr is not None:
                d = float(np.hypot(tr.pos()[0] - self.path_xy[idx, 0],
                                   tr.pos()[1] - self.path_xy[idx, 1]))
                want = max(d - 0.0, 0.0) / max(self.follow_gap_s, 1e-3)
                res['speed_cap'] = max(min(want, float(np.hypot(*tr.vel())) + 0.1),
                                       self.creep_speed)
        elif res['min_clear'] <= self.clear_min:
            res['action'] = 'stop'
            res['speed_cap'] = 0.0
        else:
            res['action'] = 'slow'
            res['speed_cap'] = self.slow_speed
        return res
