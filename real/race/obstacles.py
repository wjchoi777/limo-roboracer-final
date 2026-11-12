#!/usr/bin/env python3
import math
from bisect import bisect_left
import os
import sys
import time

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
        self.state_t = t
        self.hits = 1
        self.misses = 0
        self.confirmed = False
        self.static = True
        self.slow_since = t
        self.speed = 0.0
        self.kind = 'unknown'
        self.origin = np.array([cluster['centre'][0], cluster['centre'][1]])
        self.displacement = 0.0
        self.free_hits = 0
        self.fast_hits = 0
        self.motion_hint = False

    def predict(self, dt, cfg):
        self.state_t += dt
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
        self.state_t = t
        self.hits += 1
        self.misses = 0
        self.speed = float(math.hypot(self.x[2], self.x[3]))
        if self.hits >= int(cfg.get('confirm_hits', 3)):
            self.confirmed = True
        self.displacement = float(math.hypot(self.x[0] - self.origin[0],
                                             self.x[1] - self.origin[1]))
        moving = (self.speed >= float(cfg.get('dynamic_speed', 0.1))
                  and self.displacement > float(cfg.get('static_disp_max_m', 0.30)))
        self.fast_hits = self.fast_hits+1 if self.speed>=float(cfg.get('dynamic_speed',.1)) else 0
        # A confirmed crossing can hit the car before travelling the 0.30 m
        # classification threshold. Keep its static occupancy, but also include
        # sustained velocity in the safety prediction during classification.
        self.motion_hint = bool(self.confirmed and self.hits>=int(cfg.get('dynamic_hits',4))
                                and self.fast_hits>=2)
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

    def motion_state(self):
        # Static occupancy stays at its last observed box during occlusion.
        # A still-active motion hypothesis has a different time origin: move
        # that hypothesis to this scan before adding future rollout time.
        dt=max(0.,self.state_t-self.t_last) if self.static and self.motion_hint else 0.
        return (float(self.x[0]+self.x[2]*dt),float(self.x[1]+self.x[3]*dt),
                float(self.x[2]),float(self.x[3]),max(self.radius(),.1))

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
                'kind': self.kind, 'misses': self.misses, 'motion_hint': self.motion_hint,
                't_first': self.t_first, 't_last': self.t_last}


class Tracker:
    def __init__(self, cfg):
        self.cfg = cfg or {}
        self.tracks = []
        self.t_last = None

    def step(self, clusters, t):
        dt = 0.1 if self.t_last is None else max(1e-3, t - self.t_last)
        self.t_last = t
        fixed = {tr.id: tr.x[:2].copy() for tr in self.tracks if tr.static}
        for tr in self.tracks:
            tr.predict(dt, self.cfg)
            tr.state_t=t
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
                # Velocity can be centroid motion from seeing another face. It
                # must not move an occluded STATIC box for its 25 s memory TTL.
                if tr.static and tr.id in fixed:
                    tr.x[:2] = fixed[tr.id]
                    if t-tr.t_last>.5:
                        tr.motion_hint=False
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

    def clear_visible_free(self, laser_pose, angles, ranges, range_min,
                           range_max, t, padding=0.2, confirmations=2):
        """Forget remembered boxes only after repeated full-cone free evidence.

        A nearer return, missing ray, occlusion or out-of-view track never counts
        as free. Freshly associated tracks are retained regardless of evidence.
        """
        ranges = np.asarray(ranges)
        angles = np.asarray(angles)
        keep = []
        removed = 0
        for tr in self.tracks:
            if not tr.static or tr.t_last >= t - 1e-9:
                tr.free_hits = 0
                keep.append(tr)
                continue
            dx, dy = tr.x[0] - laser_pose[0], tr.x[1] - laser_pose[1]
            distance = math.hypot(dx, dy)
            radius = tr.radius() + padding
            bearing = math.atan2(dy, dx) - laser_pose[2]
            delta = np.arctan2(np.sin(angles - bearing), np.cos(angles - bearing))
            cone = np.abs(delta) <= math.atan2(radius, max(distance, 1e-3))
            rr = ranges[cone]
            free = (len(rr) >= 3 and np.all(np.isfinite(rr))
                    and np.all((rr > range_min) & (rr < range_max))
                    and float(rr.min()) > distance + radius)
            tr.free_hits = tr.free_hits + 1 if free else 0
            if tr.free_hits >= confirmations:
                removed += 1
            else:
                keep.append(tr)
        self.tracks = keep
        return removed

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


def solid_body_obstacle_distance(pose, length, width, obs_pts):
    """Point clearance from the solid body, including its interior."""
    if not len(obs_pts):
        return float('inf')
    pts = np.asarray(obs_pts, dtype=float)
    if (not np.isfinite(pts).all() or not all(math.isfinite(v) for v in pose)
            or not math.isfinite(length) or not math.isfinite(width)
            or min(length, width) <= 0.):
        return -1.
    dx, dy = pts[:, 0] - pose[0], pts[:, 1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    return float(np.hypot(np.maximum(np.abs(lx) - length / 2., 0.),
                         np.maximum(np.abs(ly) - width / 2., 0.)).min())


def braking_sweep_is_safe(points, speed, kappa, length, width, decel,
                           reaction_s=.15, margin=.06, deadline=None):
    """Independent raw-scan check, in the CURRENT body frame, without map TF.

    This checks the reaction+braking tube, not a long-term moving-object plan.
    Already-close side returns may be escaped without decreasing their gap.
    """
    values=(speed,kappa,length,width,decel,reaction_s,margin)
    if (not all(math.isfinite(v) for v in values) or speed<0.
            or min(length,width,decel)<=0. or min(reaction_s,margin)<0.):
        return False
    # Controller speed/path arrays can supply NumPy scalars. Keep this bounded
    # control-path loop in Python floats; NumPy scalar arithmetic surrenders the
    # GIL repeatedly and can exhaust the deadline under planner contention.
    speed,kappa,length,width,decel,reaction_s,margin=map(float,values)
    distance=speed*reaction_s+speed*speed/(2.*decel)
    steps=max(1,int(math.ceil(distance/.02)))
    states=[]
    min_x=min_y=float('inf');max_x=max_y=float('-inf')
    for i in range(steps+1):
        if deadline is not None and time.monotonic()>=deadline:
            return False
        d=distance*i/steps;turn=d*kappa;c,s=math.cos(turn),math.sin(turn)
        if abs(kappa)<1e-9:x,y=d,0.
        else:x,y=math.sin(turn)/kappa,(1.-math.cos(turn))/kappa
        ex,ey=abs(c)*length/2.+abs(s)*width/2.+margin,abs(s)*length/2.+abs(c)*width/2.+margin
        min_x=min(min_x,x-ex);max_x=max(max_x,x+ex)
        min_y=min(min_y,y-ey);max_y=max(max_y,y+ey)
        states.append((x,y,c,s))
    nearby=[]
    def gap(px,py,x,y,c,s):
        dx,dy=px-x,py-y
        return math.hypot(max(abs(c*dx+s*dy)-length/2.,0.),
                          max(abs(-s*dx+c*dy)-width/2.,0.))
    for j,(px,py) in enumerate(points):
        if j%64==0 and deadline is not None and time.monotonic()>=deadline:
            return False
        if not math.isfinite(px) or not math.isfinite(py):
            return False
        px,py=float(px),float(py)
        if px<min_x or px>max_x or py<min_y or py>max_y:
            continue
        current=gap(px,py,0.,0.,1.,0.)
        if current<=0.:
            return False
        nearby.append((px,py,min(margin,current)))
    for x,y,c,s in states:
        if deadline is not None and time.monotonic()>=deadline:
            return False
        for px,py,need in nearby:
            if gap(px,py,x,y,c,s)<need-1e-8:
                return False
    return True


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
        self.kappa = path['path_kappa']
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
        self.commit_eps = float(c.get('commit_eps_m', 0.06))
        self.rollout_candidates = int(c.get('rollout_candidates', 4))
        self.wall_clear_floor = float(c.get('wall_clear_floor_m', 0.02))
        self.obs_clear_floor = float(c.get('obs_clear_floor_m', 0.06))
        self.relax_steps = int(c.get('relax_steps', 3))
        self.relaxed_speed_min = float(c.get('relaxed_speed_min_mps', 0.2))
        self.relax_budget_s = float(c.get('relax_budget_ms', 30.0)) / 1000.0
        self.relax_stats = {}
        self.kappa_gate = bool(c.get('kappa_gate_enable', False))
        self.kappa_gate_max = float(c.get('kappa_gate_max', 2.0))
        self.apex_kappa = float(c.get('apex_kappa', 0.8))
        self.apex_outer_strict = float(c.get('apex_outer_strict', 0.6))
        self.kappa_reject = 0
        self.cur_idx = None
        self.cur_lat_i = 0.
        self.collision_obs = None
        self.dynamic_obstacles = ()
        self.obstacle_age = 0.
        self.coarse_step = float(c.get('coarse_step_m', 0.12))
        self.budget_s = float(c.get('budget_ms', 45.0)) / 1000.0
        self.checker = None
        self.last_rollout = None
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

    def _body_local(self, n_side=3):
        if getattr(self, '_blocal', None) is not None:
            return self._blocal
        hx, hy = 0.5 * self.length, 0.5 * self.width
        pts = []
        for a in np.linspace(-hx, hx, n_side):
            pts += [(a, -hy), (a, hy)]
        for b in np.linspace(-hy, hy, n_side):
            pts += [(-hx, b), (hx, b)]
        self._blocal = np.array(pts)
        return self._blocal

    def _clear_for_offset(self, idxs, offset_profile, obs_pts):
        k = np.arange(0, len(idxs), self.check_stride)
        i = idxs[k]
        o = np.asarray(offset_profile)[k]
        cx = self.path_xy[i, 0] + self.normals[i, 0] * o
        cy = self.path_xy[i, 1] + self.normals[i, 1] * o
        yaw = np.asarray(self.heading)[i]
        b = self._body_local()
        c, sn = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        fx = cx[:, None] + c * b[None, :, 0] - sn * b[None, :, 1]
        fy = cy[:, None] + sn * b[None, :, 0] + c * b[None, :, 1]
        flat = np.stack([fx.ravel(), fy.ravel()], axis=1)
        worst_wall = float(self.field.clearance_pts(flat).min())
        worst_obs = float('inf')
        if len(obs_pts):
            op = np.asarray(obs_pts)
            dx = op[None,:,0] - cx[:,None]
            dy = op[None,:,1] - cy[:,None]
            lx = c*dx + sn*dy
            ly = -sn*dx + c*dy
            ddx = np.maximum(np.abs(lx)-self.length/2., 0.)
            ddy = np.maximum(np.abs(ly)-self.width/2., 0.)
            worst_obs = float(np.hypot(ddx,ddy).min())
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

    def _offset_magnitudes(self, mag_limit):
        # Include the first feasible offset, not only a fine window around the
        # largest geometric clearance. PP can cut that wider route into a wall.
        return np.unique(np.r_[np.arange(0., mag_limit + 1e-9, self.offset_step),
                               mag_limit])

    def relax_ladder(self):
        out = [(self.obs_clear_min, self.wall_clear_min, 0)]
        n = max(1, self.relax_steps)
        for k in range(1, n + 1):
            w = self.wall_clear_min + (self.wall_clear_floor - self.wall_clear_min) * k / n
            out.append((self.obs_clear_min, w, 1))
        for k in range(1, n + 1):
            o = self.obs_clear_min + (self.obs_clear_floor - self.obs_clear_min) * k / n
            out.append((o, self.wall_clear_floor, 2))
        return out

    def _reachable(self, value, idxs, ja, n_back, ramp_in_pts):
        if not self.kappa_gate or abs(value) < 1e-6:
            return True
        span = min(int(ramp_in_pts), max(1, int(ja) - int(n_back)))
        s = max(self.mean_ds, span * self.mean_ds)
        need = 2.0 * abs(value) / (s * s)
        lo = max(0, int(ja) - int(ramp_in_pts))
        kp = float(np.mean(self.kappa[idxs[lo:int(ja) + 1]])) if int(ja) > lo else 0.0
        budget = self.kappa_gate_max - abs(kp)
        if abs(kp) >= self.apex_kappa and value * kp < 0.0:
            budget *= self.apex_outer_strict
        return need <= max(budget, 0.0)

    def _search_stage(self, idxs, ja, jb, ramp_in_pts, ramp_out_pts, pts,
                      hi_off, lo_off, prev_sign, need_obs, need_wall, t_budget,
                      n_back=0):
        best = None
        per_side = {}
        for sign, name, limit in ((1.0, 'left', hi_off), (-1.0, 'right', lo_off)):
            mag_limit = abs(limit)
            if mag_limit < 1e-6:
                continue
            mags = self._offset_magnitudes(mag_limit)
            for m in mags:
                if time.monotonic() > t_budget:
                    break
                value = sign * m
                if not self._reachable(value, idxs, ja, n_back, ramp_in_pts):
                    self.kappa_reject += 1
                    continue
                prof = self._profile(len(idxs), ja, jb, value, ramp_in_pts, ramp_out_pts)
                do, dw = self._clear_for_offset(idxs, prof, pts)
                if do >= need_obs and dw >= need_wall:
                    score = (min(do, self.obs_clear_want), -abs(m))
                    cand = {'side': name, 'offset': value, 'obs_clear': do,
                            'wall_clear': dw, 'profile': prof, 'score': score,
                            'feasible': True}
                    per_side.setdefault(name + '_entry', cand)
                    if name not in per_side or score > per_side[name]['score']:
                        per_side[name] = cand
                    if best is None or score > best['score']:
                        best = cand
                    if do >= self.obs_clear_want:
                        break
        if prev_sign != 0.0 and best is not None:
            keep = per_side.get('left' if prev_sign > 0 else 'right')
            if keep is not None and keep['obs_clear'] >= need_obs:
                if keep['side'] != best['side']:
                    keep = dict(keep)
                    keep['held'] = True
                best = keep
        return best, per_side

    def _fallback_stage(self, idxs, ja, jb, ramp_in_pts, ramp_out_pts, pts,
                        hi_off, lo_off, need_wall, deadline=None):
        fallback = None
        for sign, name, limit in ((1.0, 'left', hi_off), (-1.0, 'right', lo_off)):
            mag_limit = abs(limit)
            mags = np.arange(0.0, mag_limit + 1e-9, self.offset_step)
            if len(mags) == 0:
                mags = np.array([0.0])
            for m in mags:
                if deadline is not None and time.monotonic() >= deadline:
                    return fallback
                value = sign * m
                prof = self._profile(len(idxs), ja, jb, value, ramp_in_pts, ramp_out_pts)
                do, dw = self._clear_for_offset(idxs, prof, pts)
                score = (do + min(dw, need_wall), -abs(m))
                cand = {'side': name, 'offset': value, 'obs_clear': do,
                        'wall_clear': dw, 'profile': prof, 'score': score,
                        'feasible': False}
                if fallback is None or score > fallback['score']:
                    fallback = cand
        return fallback

    def attach_checker(self, checker):
        self.checker = checker

    def _full_offset(self, idxs, prof):
        full = np.zeros(self.n)
        full[idxs] = prof
        return full

    def _rollout_clear(self, pose, v, kappa0, idxs, prof, obs_pts, reach_m=None,
                       start_idx=None, deadline=None):
        if deadline is not None and time.monotonic() >= deadline:
            return None
        if self.checker is None or pose is None:
            return None
        full = self._full_offset(idxs, prof)
        vv = max(v, 0.15)
        hz = None if reach_m is None else self.checker.horizon_for(reach_m, vv)
        traj = self.checker.rollout_fast(pose, vv, kappa0, full, horizon=hz,
                                    start_idx=start_idx, deadline=deadline, initial_lat_i=self.cur_lat_i)
        if traj is None:
            return None
        do, dw = self.checker.clearances(
            traj, obs_pts if self.collision_obs is None else self.collision_obs,
            dynamic_obstacles=self.dynamic_obstacles, age=self.obstacle_age)
        if deadline is not None and time.monotonic() >= deadline:
            return None
        return {'obs_clear': do, 'wall_clear': dw, 'traj': traj, 'horizon_s': hz}

    def _rollout_pick(self, shortlist, pose, v, kappa0, idxs, pts, reach,
                      need_obs, need_wall, prev_sign, deadline=None):
        graded = []
        for cand in shortlist:
            rr = self._rollout_clear(pose, v, kappa0, idxs, cand['profile'], pts,
                                     reach_m=reach, start_idx=self.cur_idx, deadline=deadline)
            if rr is None:
                continue
            c2 = dict(cand)
            c2['plan_obs_clear'] = cand['obs_clear']
            c2['obs_clear'] = rr['obs_clear']
            c2['wall_clear'] = min(cand['wall_clear'], rr['wall_clear'])
            c2['rollout'] = True
            graded.append(c2)
        ok = [c for c in graded
              if c['obs_clear'] >= need_obs and c['wall_clear'] >= need_wall]
        if not ok:
            return None, graded
        if prev_sign != 0.0:
            same = [c for c in ok
                    if (c['offset'] * prev_sign) >= 0 or abs(c['offset']) < 1e-9]
            pool = same or ok
        else:
            pool = ok
        return max(pool, key=lambda c: (min(c['obs_clear'], self.obs_clear_want),
                                        -abs(c['offset']))), graded

    def _shortlist(self, best, per_side):
        shortlist = []
        def put(candidate):
            if candidate is not None and all(candidate is not c for c in shortlist):
                shortlist.append(candidate)
        put(best)
        if best is not None:
            put(per_side.get(best['side'] + '_entry'))
        for side in ('left', 'right'):
            put(per_side.get(side))
            put(per_side.get(side + '_entry'))
        return shortlist[:max(1, self.rollout_candidates)]

    def plan(self, start_idx, n_ahead, n_back, obs_pts, prev_offset, speed_max,
             pose=None, v=0.0, kappa0=0.0, prev_cap=None, static_obs=None,
             dynamic_obstacles=(), obstacle_age=0., initial_lat_i=0.):
        self.cur_lat_i = initial_lat_i
        self.collision_obs = static_obs
        self.dynamic_obstacles = dynamic_obstacles
        self.obstacle_age = obstacle_age
        started = time.monotonic()
        self.cur_idx = int(start_idx)
        idxs = (start_idx + np.arange(-n_back, n_ahead)) % self.n
        off = np.zeros(len(idxs))
        cap = np.full(len(idxs), speed_max)
        info = []
        # A validated plan is a commitment, not a per-scan lateral step. Keep
        # its entry/exit ramps while they remain safe from the CURRENT pose.
        # Classification changes or a temporarily invisible obstacle must not
        # reset an executing avoidance to the global centreline.
        deadline = started + self.budget_s + self.relax_budget_s
        old = np.asarray(prev_offset)[idxs]
        current_cap = 0. if prev_cap is None else max(self.relaxed_speed_min,float(prev_cap[start_idx]))
        if (self.checker is not None and pose is not None and current_cap > 1e-6
                and np.any(np.abs(old) > .02)):
            reach = max(self.ramp_out_m, float(np.max(np.where(np.abs(old)>.02)[0]))*self.mean_ds)
            velocities = {max(v,.15), max(current_cap,.15), self.relaxed_speed_min}
            checks = [self._rollout_clear(pose,vv,kappa0,idxs,old,obs_pts,
                                         reach_m=reach,start_idx=start_idx,deadline=deadline)
                      for vv in sorted(velocities)]
            if all(c is not None for c in checks):
                oc = min(c['obs_clear'] for c in checks)
                wc = min(c['wall_clear'] for c in checks)
                if oc >= self.obs_clear_floor and wc >= self.wall_clear_floor:
                    relaxed = oc < self.obs_clear_min or wc < self.wall_clear_min
                    previous_caps = np.asarray(prev_cap)[idxs]
                    caps = np.minimum(np.where(previous_caps>1e-6,previous_caps,
                                               self.relaxed_speed_min),speed_max)
                    if relaxed:
                        caps = np.minimum(caps,self.relaxed_speed_min)
                    info.append(dict(idx_a=int(idxs[0]),idx_b=int(idxs[-1]),side='committed',
                                     offset=float(old[np.argmax(np.abs(old))]),obs_clear=oc,
                                     wall_clear=wc,feasible=True,rollout=True,held=True,
                                     relax_stage=2 if relaxed else 0,
                                     need_obs=self.obs_clear_floor if relaxed else self.obs_clear_min,
                                     need_wall=self.wall_clear_floor if relaxed else self.wall_clear_min,
                                     speed_cap=float(caps.min()),reason='validated_commitment'))
                    return idxs,old.copy(),caps,info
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
        plan_deadline = started + self.budget_s
        relax_deadline = plan_deadline + self.relax_budget_s
        live = [g for g in groups if len(g) > 0]
        n_live = max(1, len(live))
        for gi, g in enumerate(live):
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
            prev_sign = 0.0
            if abs(prev) > self.commit_eps:
                prev_sign = 1.0 if prev > 0 else -1.0
            best = None
            per_side = {}
            need_obs = self.obs_clear_min
            need_wall = self.wall_clear_min
            relax_stage = 0
            seg_share = max(0.0, plan_deadline - time.monotonic()) / max(1, n_live - gi)
            t_budget = time.monotonic() + seg_share
            ladder = self.relax_ladder()
            reach = (jb + ramp_out_pts) * self.mean_ds
            use_rollout = self.checker is not None and pose is not None
            checked = None
            near_miss = None
            for si, (n_o, n_w, stg) in enumerate(ladder):
                need_obs, need_wall, relax_stage = n_o, n_w, stg
                if si == 0:
                    stage_budget = t_budget
                else:
                    left = max(0.0, relax_deadline - time.monotonic())
                    stage_budget = time.monotonic() + left / max(
                        1, (n_live - gi) * (len(ladder) - si))
                key = 'tried%d' % stg
                self.relax_stats[key] = self.relax_stats.get(key, 0) + 1
                best, per_side = self._search_stage(
                    idxs, ja, jb, ramp_in_pts, ramp_out_pts, pts,
                    hi_off, lo_off, prev_sign, need_obs, need_wall, stage_budget,
                    n_back)
                if best is not None and not use_rollout:
                    break
                if best is not None:
                    checked, graded = self._rollout_pick(
                        self._shortlist(best, per_side), pose, v, kappa0, idxs, pts,
                        reach, need_obs, need_wall, prev_sign, deadline=relax_deadline)
                    if checked is not None:
                        break
                    if graded:
                        cand = max(graded, key=lambda c: (c['obs_clear'],
                                                          -abs(c['offset'])))
                        if near_miss is None or cand['obs_clear'] > near_miss['obs_clear']:
                            near_miss = dict(cand)
                            near_miss['feasible'] = False
                    key = 'rollout_reject%d' % stg
                    self.relax_stats[key] = self.relax_stats.get(key, 0) + 1
                    best = None
                if time.monotonic() > relax_deadline:
                    break
            if checked is None and best is None:
                relax_stage = 3
                best = self._fallback_stage(idxs, ja, jb, ramp_in_pts, ramp_out_pts,
                                            pts, hi_off, lo_off, need_wall, deadline=relax_deadline)
                if best is not None and use_rollout:
                    checked, graded = self._rollout_pick(
                        self._shortlist(best, {}), pose, v, kappa0, idxs, pts,
                        reach, need_obs, need_wall, prev_sign, deadline=relax_deadline)
                    if checked is None:
                        best = near_miss if near_miss is not None else best
                        if best is not None:
                            best = dict(best)
                            best['feasible'] = False
            if checked is not None:
                best = checked
            if best is None:
                cap[:] = 0.
                info.append(dict(idx_a=int(idxs[ja]), idx_b=int(idxs[jb]),
                                 side='hold', offset=0., obs_clear=0., wall_clear=0.,
                                 feasible=False, relax_stage=3, speed_cap=0.,
                                 need_obs=need_obs, need_wall=need_wall,
                                 reason='budget_or_no_candidate'))
                continue
            best['relax_stage'] = relax_stage
            best['need_obs'] = need_obs
            best['need_wall'] = need_wall
            key = 'stage%d' % relax_stage
            self.relax_stats[key] = self.relax_stats.get(key, 0) + 1
            prof = best['profile']
            rep = np.abs(prof) > np.abs(off)
            off[rep] = prof[rep]
            frac = min(max(best['obs_clear'] / max(self.speed_clear_ref, 1e-3), 0.0), 1.0)
            floor = self.relaxed_speed_min if relax_stage > 0 else self.speed_min
            seg_cap = floor + (speed_max - floor) * frac
            if relax_stage > 0:
                seg_cap = min(seg_cap, max(floor, self.speed_min * (1.0 - 0.25 * relax_stage)))
            if not best.get('feasible', True):
                seg_cap = 0.0
                self.relax_stats['no_feasible_plan'] = self.relax_stats.get(
                    'no_feasible_plan', 0) + 1
            act = np.abs(prof) > 1e-6
            act[ja:jb + 1] = True
            cap[act] = np.minimum(cap[act], seg_cap)
            info.append({'idx_a': int(idxs[ja]), 'idx_b': int(idxs[jb]),
                         'side': best['side'], 'offset': float(best['offset']),
                         'obs_clear': float(best['obs_clear']),
                         'wall_clear': float(best['wall_clear']),
                         'feasible': bool(best['feasible']),
                         'held': bool(best.get('held', False)),
                         'rollout': bool(best.get('rollout', False)),
                         'relax_stage': int(best.get('relax_stage', 0)),
                         'need_obs': float(best.get('need_obs', self.obs_clear_min)),
                         'need_wall': float(best.get('need_wall', self.wall_clear_min)),
                         'plan_obs_clear': float(best.get('plan_obs_clear',
                                                          best['obs_clear'])),
                         'speed_cap': float(seg_cap),
                         'room_l': room_l, 'room_r': room_r,
                         'n_points': int(len(g))})
        return idxs, off, cap, info


def moving_trajectory_safety(traj, objects, length, width, margin, age=0.):
    """Check time-matched moving circles against a solid vehicle rectangle."""
    if traj is None or len(traj)<2:
        return False,-1.,0.,0
    if not len(objects):
        return True,float('inf'),0.,0
    objects=np.asarray(objects,dtype=float)
    if (not np.isfinite(objects).all() or not np.isfinite(np.asarray(traj)).all()
            or np.any(objects[:,4]<0.)):
        return False,-1.,0.,0
    states = np.asarray(traj)
    tt,x,y,yaw = states.T
    ox = objects[None,:,0] + (tt[:,None]+age)*objects[None,:,2]
    oy = objects[None,:,1] + (tt[:,None]+age)*objects[None,:,3]
    dx,dy = ox-x[:,None],oy-y[:,None]
    c,sn = np.cos(yaw)[:,None],np.sin(yaw)[:,None]
    lx,ly = c*dx+sn*dy,-sn*dx+c*dy
    gaps = np.hypot(np.maximum(np.abs(lx)-length/2,0.),
                    np.maximum(np.abs(ly)-width/2,0.))-np.maximum(objects[None,:,4],.1)
    # Already-close objects may be escaped only without moving closer,
    # and with the full margin restored by the end of the rollout.
    need = np.minimum(margin, np.maximum(gaps[0], 0.))
    safe = bool(np.all(gaps.min(axis=0) >= need-1e-8)
                and np.all(gaps[-1] >= margin)
                and np.all(gaps[0] > 0.))
    k,j = np.unravel_index(np.argmin(gaps),gaps.shape)
    return safe,float(gaps[k,j]),float(tt[k]),int(j)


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

    def assess_motion(self, ego_factory, requested_speed, tracks, age=0.0):
        """Choose a speed on actual-pose rollouts against time-matched tracks."""
        dyn = [t for t in tracks if t.confirmed and (not t.static or getattr(t,'motion_hint',False))]
        res = dict(action='none', min_clear=float('inf'), speed_cap=None,
                   track_id=None, kind=None, conflict=False, follow=False,
                   min_t=None, motion_verified=True)
        if not dyn:
            return res
        objects = np.array([t.motion_state() for t in dyn])

        def grade(traj):
            return moving_trajectory_safety(traj,objects,self.length,self.width,self.clear_min,age)

        speeds = sorted(set([requested_speed, requested_speed*.75, requested_speed*.5,
                             requested_speed*.25, min(self.creep_speed,requested_speed),0.]),reverse=True)
        worst = None
        for speed in speeds:
            trajectories = ego_factory(speed)
            graded = [grade(traj) for traj in trajectories if traj is not None]
            if len(graded) != len(trajectories) or not graded:
                continue
            worst = min(graded,key=lambda v:v[1])
            if all(g[0] for g in graded):
                res.update(min_clear=worst[1],min_t=worst[2],track_id=dyn[worst[3]].id,
                           kind=dyn[worst[3]].kind)
                if speed < requested_speed-1e-6:
                    res.update(action='slow' if speed>1e-6 else 'stop',
                               speed_cap=speed, conflict=True)
                return res
        res.update(action='stop',speed_cap=0.,conflict=True)
        if worst is not None:
            res.update(min_clear=worst[1],min_t=worst[2],track_id=dyn[worst[3]].id,
                       kind=dyn[worst[3]].kind)
        return res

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


class TrajectoryChecker:
    def __init__(self, path, field, ctl, body, cfg):
        self.path_xy = path['path_xy']
        self.normals = path['path_normals']
        self.heading = path['path_heading']
        self.path_s = np.concatenate([[0.0], np.cumsum(path['path_ds'])])[:-1]
        self.total_s = float(path['path_ds'].sum())
        self.n = len(self.path_xy)
        self.field = field
        c = cfg or {}
        self.dt = float(c.get('step_s', 0.06))
        self.horizon = float(c.get('horizon_s', 2.0))
        self.min_horizon = float(c.get('horizon_min_s', 1.5))
        self.max_horizon = float(c.get('horizon_max_s', 9.0))
        self.reach_pad_m = float(c.get('reach_pad_m', 0.6))
        self.length = float(body['length'])
        self.width = float(body['width'])
        self.ld_base = float(ctl.get('lookahead_base', 0.20))
        self.ld_gain = float(ctl.get('lookahead_gain', 0.30))
        self.ld_min = float(ctl.get('lookahead_min', 0.12))
        self.ld_floor = (float(ctl.get('lookahead_floor_m',.35))
                         if ctl.get('lookahead_floor_enable',False) else 0.)
        self.kappa_max = float(ctl.get('kappa_max', 2.0))
        self.kappa_rate = float(ctl.get('kappa_rate_limit', 5.0))
        self.lat_i_gain = float(ctl.get('lat_i_gain', 0.08))
        self.lat_i_clamp = float(ctl.get('lat_i_clamp', 0.15))
        self.lat_i_leak = float(ctl.get('lat_i_leak_s', 2.0))
        self.avoid_ctl = dict(ctl.get('avoid_control', {}))
        # Fixed circuit geometry, cached as scalars for the control guard.
        self._xy_tuples=tuple(map(tuple,self.path_xy.tolist()))
        self._normal_tuples=tuple(map(tuple,self.normals.tolist()))
        self._s_tuple=tuple(self.path_s.tolist())

    def lookahead(self, v):
        return max(self.ld_min, self.ld_base + self.ld_gain * max(v, 0.0))

    def nearest_global(self, x, y):
        d = np.hypot(self.path_xy[:, 0] - x, self.path_xy[:, 1] - y)
        return int(np.argmin(d))

    def nearest(self, x, y, hint):
        window = 50
        lo = hint - 10
        idxs = (np.arange(lo, lo + window) % self.n)
        d = np.hypot(self.path_xy[idxs, 0] - x, self.path_xy[idxs, 1] - y)
        return int(idxs[int(np.argmin(d))])

    def horizon_for(self, distance_m, v):
        need = (float(distance_m) + self.reach_pad_m) / max(float(v), 0.1)
        return float(min(max(need, self.horizon), self.max_horizon))

    def rollout(self, pose, v, kappa0, offset_full, horizon=None, start_idx=None, deadline=None, v_target=None, accel=0.6, initial_lat_i=0., lookahead_speed=None, avoiding=None, integral_enabled=True):
        horizon = self.horizon if horizon is None else horizon
        x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        kappa = float(kappa0)
        lat_i = initial_lat_i
        if avoiding is None:
            avoiding = bool(np.any(np.abs(offset_full) > .02))
        ac = self.avoid_ctl if avoiding else {}
        ld_base = float(ac.get('lookahead_base_m', self.ld_base))
        ld_gain = float(ac.get('lookahead_gain', self.ld_gain))
        ld_min = float(ac.get('lookahead_min_m', self.ld_min))
        i_gain = float(ac.get('lat_i_gain', self.lat_i_gain))
        if not integral_enabled:
            lat_i=0.;i_gain=0.
        i_clamp = float(ac.get('lat_i_clamp', self.lat_i_clamp))
        if start_idx is None:
            idx = self.nearest_global(x, y)
        else:
            idx = self.nearest(x, y, int(start_idx))
        out = [(0.0, x, y, yaw)]
        steps = max(1, int(round(horizon / self.dt)))
        for k in range(steps):
            if deadline is not None and k % 8 == 0 and time.monotonic() >= deadline:
                return None
            idx = self.nearest(x, y, idx)
            ld = max(ld_min,self.ld_floor,ld_base+ld_gain*max(v,0. if lookahead_speed is None else lookahead_speed))
            s = (self.path_s[idx] + ld) % self.total_s
            t_idx = int(np.searchsorted(self.path_s, s) % self.n)
            o = float(offset_full[t_idx])
            tx = self.path_xy[t_idx, 0] + self.normals[t_idx, 0] * o
            ty = self.path_xy[t_idx, 1] + self.normals[t_idx, 1] * o
            dx, dy = tx - x, ty - y
            lx = math.cos(-yaw) * dx - math.sin(-yaw) * dy
            ly = math.sin(-yaw) * dx + math.cos(-yaw) * dy
            ld2 = lx * lx + ly * ly
            k_pp = 0.0 if ld2 < 1e-6 else 2.0 * ly / ld2
            nrm = self.normals[idx]
            lat = ((x - self.path_xy[idx, 0]) * nrm[0] + (y - self.path_xy[idx, 1]) * nrm[1])
            lat_i += -i_gain * (lat - float(offset_full[idx])) * self.dt
            lat_i -= lat_i * (self.dt / max(self.lat_i_leak,1e-3))
            lat_i = max(-i_clamp, min(i_clamp, lat_i))
            k_cmd = max(-self.kappa_max, min(self.kappa_max, k_pp + lat_i))
            step_lim = self.kappa_rate * self.dt
            k_cmd = max(kappa - step_lim, min(kappa + step_lim, k_cmd))
            kappa = k_cmd
            if v_target is not None:
                v = max(v-accel*self.dt,min(v+accel*self.dt,v_target))
            x += v * math.cos(yaw) * self.dt
            y += v * math.sin(yaw) * self.dt
            yaw = wrap_angle(yaw + v * kappa * self.dt)
            out.append(((k + 1) * self.dt, x, y, yaw))
        return out

    def rollout_fast(self, pose, v, kappa0, offset_full, horizon=None, start_idx=None, deadline=None, v_target=None, accel=0.6, initial_lat_i=0., lookahead_speed=None, avoiding=None, integral_enabled=True):
        horizon = self.horizon if horizon is None else horizon
        # Keep the same PP/acceleration recurrence, but avoid releasing the
        # GIL to NumPy for every tiny nearest-point query. A concurrent planner
        # otherwise repeatedly preempts the 12 ms control-guard budget.
        xy=self._xy_tuples;normal=self._normal_tuples;s_path=self._s_tuple
        n=self.n
        def near_scalar(px,py,hint):
            best=None;distance=float('inf')
            for j in range(hint-10,hint+40):
                i=j%n
                d=math.hypot(xy[i][0]-px,xy[i][1]-py)
                if d<distance:best=i;distance=d
            return best
        x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        kappa = float(kappa0)
        lat_i = initial_lat_i
        if avoiding is None:
            avoiding = bool(np.any(np.abs(offset_full) > .02))
        ac = self.avoid_ctl if avoiding else {}
        ld_base = float(ac.get('lookahead_base_m', self.ld_base))
        ld_gain = float(ac.get('lookahead_gain', self.ld_gain))
        ld_min = float(ac.get('lookahead_min_m', self.ld_min))
        i_gain = float(ac.get('lat_i_gain', self.lat_i_gain))
        if not integral_enabled:
            lat_i=0.;i_gain=0.
        i_clamp = float(ac.get('lat_i_clamp', self.lat_i_clamp))
        if start_idx is None:
            idx = min(range(n),key=lambda i:math.hypot(xy[i][0]-x,xy[i][1]-y))
        else:
            idx = near_scalar(x,y,int(start_idx))
        out = [(0.0, x, y, yaw)]
        steps = max(1, int(round(horizon / self.dt)))
        for k in range(steps):
            if deadline is not None and k % 8 == 0 and time.monotonic() >= deadline:
                return None
            idx = near_scalar(x,y,idx)
            ld = max(ld_min,self.ld_floor,ld_base+ld_gain*max(v,0. if lookahead_speed is None else lookahead_speed))
            s = (s_path[idx] + ld) % self.total_s
            t_idx = bisect_left(s_path,s)%n
            o = float(offset_full[t_idx])
            tx = xy[t_idx][0] + normal[t_idx][0] * o
            ty = xy[t_idx][1] + normal[t_idx][1] * o
            dx, dy = tx - x, ty - y
            lx = math.cos(-yaw) * dx - math.sin(-yaw) * dy
            ly = math.sin(-yaw) * dx + math.cos(-yaw) * dy
            ld2 = lx * lx + ly * ly
            k_pp = 0.0 if ld2 < 1e-6 else 2.0 * ly / ld2
            nrm = normal[idx]
            lat = ((x - xy[idx][0]) * nrm[0] + (y - xy[idx][1]) * nrm[1])
            lat_i += -i_gain * (lat - float(offset_full[idx])) * self.dt
            lat_i -= lat_i * (self.dt / max(self.lat_i_leak,1e-3))
            lat_i = max(-i_clamp, min(i_clamp, lat_i))
            k_cmd = max(-self.kappa_max, min(self.kappa_max, k_pp + lat_i))
            step_lim = self.kappa_rate * self.dt
            k_cmd = max(kappa - step_lim, min(kappa + step_lim, k_cmd))
            kappa = k_cmd
            if v_target is not None:
                v = max(v-accel*self.dt,min(v+accel*self.dt,v_target))
            x += v * math.cos(yaw) * self.dt
            y += v * math.sin(yaw) * self.dt
            yaw = wrap_angle(yaw + v * kappa * self.dt)
            out.append(((k + 1) * self.dt, x, y, yaw))
        return out

    def clearances(self, traj, obs_pts, stride=2, dynamic_obstacles=(), age=0.0):
        if not traj:
            return -1.0, -1.0
        states = np.asarray(traj, dtype=float)[::stride]
        if not np.isfinite(states).all():
            return -1.0, -1.0
        t, x, y, yaw = states.T
        c, sn = np.cos(yaw), np.sin(yaw)
        local = footprint(0., 0., 0., self.length, self.width, n_side=3)
        fx = x[:, None] + c[:, None]*local[:, 0] - sn[:, None]*local[:, 1]
        fy = y[:, None] + sn[:, None]*local[:, 0] + c[:, None]*local[:, 1]
        wall = float(self.field.clearance(fx.ravel(), fy.ravel()).min())

        def solid_distance(px, py, radii=0.):
            dx, dy = px-x[:,None], py-y[:,None]
            lx = c[:,None]*dx + sn[:,None]*dy
            ly = -sn[:,None]*dx + c[:,None]*dy
            ddx = np.maximum(np.abs(lx)-self.length/2., 0.)
            ddy = np.maximum(np.abs(ly)-self.width/2., 0.)
            return float((np.hypot(ddx,ddy)-radii).min())

        obs = float('inf')
        if len(obs_pts):
            points = np.asarray(obs_pts)
            obs = solid_distance(points[None,:,0], points[None,:,1])
        if len(dynamic_obstacles):
            dyn = np.asarray(dynamic_obstacles,dtype=float)
            px = dyn[None,:,0] + (t[:,None]+age)*dyn[None,:,2]
            py = dyn[None,:,1] + (t[:,None]+age)*dyn[None,:,3]
            obs = min(obs,solid_distance(px,py,dyn[None,:,4]))
        return obs, wall


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))
