import math
import time

import numpy as np

import obstacles as ob


def quintic_coeffs(d0, dd0, df, length):
    L = max(float(length), 1e-6)
    m = np.array([[L ** 3, L ** 4, L ** 5],
                  [3.0 * L ** 2, 4.0 * L ** 3, 5.0 * L ** 4],
                  [6.0 * L, 12.0 * L ** 2, 20.0 * L ** 3]])
    rhs = np.array([df - d0 - dd0 * L, -dd0, 0.0])
    a3, a4, a5 = np.linalg.solve(m, rhs)
    return np.array([d0, dd0, 0.0, a3, a4, a5])


def quintic_eval(coeffs, s):
    s = np.asarray(s, dtype=float)
    return (coeffs[0] + coeffs[1] * s + coeffs[2] * s ** 2 + coeffs[3] * s ** 3
            + coeffs[4] * s ** 4 + coeffs[5] * s ** 5)


def shape_caps_backward(cap, ds, a_long):
    out = np.array(cap, dtype=float)
    for k in range(len(out) - 2, -1, -1):
        allowed = math.sqrt(max(out[k + 1], 0.0) ** 2 + 2.0 * a_long * max(ds[k], 1e-6))
        if out[k] > allowed:
            out[k] = allowed
    return out


def interval_filter(values, intervals, need):
    keep = np.ones(len(values), dtype=bool)
    for lo, hi in intervals:
        keep &= (values >= hi + need) | (values <= lo - need)
    return keep


class FrenetPlanner:
    def __init__(self, field, path, cfg, body, plan_cfg=None):
        self.field = field
        self.path_xy = np.asarray(path['path_xy'], dtype=float)
        self.normals = np.asarray(path['path_normals'], dtype=float)
        self.heading = np.asarray(path['path_heading'], dtype=float)
        self.kappa = np.asarray(path['path_kappa'], dtype=float)
        self.ds = np.asarray(path['path_ds'], dtype=float)
        self.left_b = np.asarray(path['left_b'], dtype=float)
        self.right_b = np.asarray(path['right_b'], dtype=float)
        self.n = len(self.path_xy)
        self.mean_ds = float(self.ds.sum()) / self.n
        c = cfg or {}
        p = plan_cfg or {}
        self.ramp_in_m = float(p.get('ramp_in_m', 2.0))
        self.d_step = float(c.get('d_step_m', 0.05))
        self.transition_min = float(c.get('transition_min_m', 0.6))
        self.return_m = float(c.get('return_m', 1.2))
        self.gate_join = float(c.get('gate_join_m', 0.6))
        self.kappa_phys = float(c.get('kappa_max', 2.0))
        self.kappa_frac = float(c.get('kappa_frac', 0.92))
        self.kappa_max = self.kappa_phys * self.kappa_frac
        self.a_lat = float(c.get('a_lat_max', 1.4))
        self.a_long = float(c.get('a_long_max', 0.6))
        self.anchor_tol = float(c.get('anchor_tol_m', 0.08))
        self.obs_clear = [float(v) for v in c.get('obs_clear_m', [0.20, 0.12, 0.06])]
        self.wall_clear = [float(v) for v in c.get('wall_clear_m', [0.05, 0.03, 0.02])]
        self.stage_speed = [float(v) for v in c.get('stage_speed_mps', [0.8, 0.3, 0.2])]
        self.speed_floor = float(c.get('speed_floor_mps', 0.3))
        self.clear_ref = float(c.get('speed_clear_ref_m', 0.34))
        self.restart_after = float(c.get('restart_after_s', 2.0))
        self.creep = float(c.get('creep_mps', 0.1))
        self.creep_obs = float(c.get('creep_obs_clear_m', 0.01))
        self.creep_wall = float(c.get('creep_wall_clear_m', 0.0))
        self.dyn_horizon = float(c.get('dyn_horizon_s', 2.5))
        self.dyn_step = float(c.get('dyn_step_s', 0.25))
        self.same_dir_cos = float(c.get('same_dir_cos', 0.6))
        self.yield_gap = float(c.get('yield_gap_m', 0.25))
        self.static_coincide = float(c.get('static_coincide_m', 0.35))
        self.slope_cap = math.tan(math.radians(float(c.get('slope_cap_deg', 20.0))))
        self.budget_s = float(c.get('budget_ms', 45.0)) / 1000.0
        self.rollout_candidates = int(c.get('rollout_candidates', 2))
        self.rollout_slack = float(c.get('rollout_slack_m', 0.05))
        self.side_switch_cost = float(c.get('side_switch_cost', 0.3))
        self.beam = int(c.get('beam', 3))
        self.max_gates = int(c.get('max_gates', 3))
        self.wall_ref = float(c.get('wall_cost_ref_m', 0.25))
        self.wall_cost = float(c.get('wall_cost', 1.0))
        self.sweep_memory = float(c.get('sweep_memory_s', 12.0))
        self.sweep_cross_frac = float(c.get('sweep_cross_frac', 0.6))
        self.sweep_move_speed = float(c.get('sweep_move_speed_mps', 0.1))
        self.pass_speed = float(c.get('pass_speed_mps', 0.7))
        self.pass_reserve = float(c.get('pass_reserve_s', 0.8))
        self.sweep_lost_hold = float(c.get('sweep_lost_hold_s', 3.0))
        self.sweep_yield_gap = float(c.get('sweep_yield_gap_m', 0.9))
        self.late_transition = bool(c.get('late_transition', False))
        lead = dict(c.get('lead', {}) or {})
        self.lead_enable = bool(int(lead.get('enable', 0)))
        self.lead_pad = float(lead.get('pad_m', 0.05))
        self.lead_speed_frac = float(lead.get('max_speed_frac', 0.85))
        self.lead_gain_min = float(lead.get('min_gain_mps', 0.15))
        self.lead_range = float(lead.get('range_m', 3.0))
        self.lead_min_ahead = float(lead.get('min_ahead_m', 1.6))
        self.lead_horizon = float(lead.get('horizon_s', 4.0))
        self.lead_reserve = float(lead.get('reserve_m', 0.5))
        self.lead_cooldown = float(lead.get('cooldown_s', 2.0))
        self.lead_backoff_enable = bool(int(lead.get('backoff', 1)))
        self.lead_backoff_drop = float(lead.get('backoff_drop_mps', 0.25))
        self.lead_backoff_floor = float(lead.get('backoff_floor_mps', 0.25))
        self.lead_backoff_max_s = float(lead.get('backoff_max_s', 6.0))
        self.lead_hold_s = float(lead.get('hold_s', 1.0))
        self.lead_min_disp = float(lead.get('min_disp_m', 0.5))
        self.lead_kappa_max = float(lead.get('kappa_max', 0.0))
        self.lead_hold_ahead = float(lead.get('hold_ahead_m', 0.0))
        self.lead_room_slack = float(lead.get('room_slack_m', 0.0))
        self.lead_pass_speed = float(lead.get('pass_speed_mps', 0.0))
        self.lead_quiet_until = 0.0
        self.lead_pass_until = 0.0
        self.lead_backoff_cap = None
        self.lead_backoff_since = None
        self.lead_gate_active = False
        self.lead_pass_events = 0
        self._yield_gap_k = None
        self._yield_sweep = False
        self._now = 0.0
        self.sweeps = []
        self.stride = int(c.get('check_stride', 1))
        self.length = float(body['length'])
        self.width = float(body['width'])
        self.hw = 0.5 * self.width
        self.hl = 0.5 * self.length
        self.checker = None
        self.relax_stats = {}
        self.kappa_reject = 0
        self.kappa_gate = False
        self.blocked_since = None
        self.last_side = 0.0
        self.last_plan_ms = 0.0
        self.trace = None
        hx, hy = self.hl, self.hw
        pts = []
        for a in np.linspace(-hx, hx, 3):
            pts += [(a, -hy), (a, hy)]
        for b in np.linspace(-hy, hy, 3):
            pts += [(-hx, b), (hx, b)]
        self._blocal = np.array(pts)

    def attach_checker(self, checker):
        self.checker = checker

    def _count(self, key):
        self.relax_stats[key] = self.relax_stats.get(key, 0) + 1

    def _note(self, *args):
        if self.trace is not None:
            self.trace.append(' '.join(str(a) for a in args))

    def _project_global(self, x, y):
        d2 = ((self.path_xy - [x, y]) ** 2).sum(axis=1)
        i = int(np.argmin(d2))
        rel = np.array([x, y]) - self.path_xy[i]
        lat = float(rel[0] * self.normals[i, 0] + rel[1] * self.normals[i, 1])
        return i, lat

    def _idx_dist(self, a, b):
        d = abs(int(a) - int(b)) % self.n
        return min(d, self.n - d)

    def _in_sweep(self, sw, i, slack=0):
        return ((int(i) - sw['ia']) % self.n) <= (sw['ib'] - sw['ia'] + 2 * slack) or \
            ((int(i) - sw['ia'] + slack) % self.n) <= (sw['ib'] - sw['ia'] + 2 * slack)

    def _update_sweeps(self, tracks, now):
        join_k = max(1, int(round(self.gate_join / self.mean_ds)))
        self.sweeps = [sw for sw in self.sweeps if now - sw['t_moving'] <= self.sweep_memory]
        for t in tracks:
            try:
                x, y = float(t['x']), float(t['y'])
                vx, vy = float(t.get('vx', 0.)), float(t.get('vy', 0.))
                r = max(float(t.get('r', 0.1)), 0.1)
            except (KeyError, TypeError, ValueError):
                continue
            if not all(math.isfinite(v) for v in (x, y, vx, vy, r)):
                continue
            speed = math.hypot(vx, vy)
            if speed < self.sweep_move_speed:
                continue
            i, lat = self._project_global(x, y)
            hit = None
            for sw in self.sweeps:
                if self._in_sweep(sw, i, join_k):
                    hit = sw
                    break
            if hit is None:
                hit = dict(ia=i, ib=i, lat_min=lat, lat_max=lat, r=r, v_max=speed, t_moving=now, n=0)
                self.sweeps.append(hit)
            else:
                c = (hit['ia'] + hit['ib']) // 2
                i_rel = i + int(round((c - i) / self.n)) * self.n
                hit['ia'] = min(hit['ia'], i_rel)
                hit['ib'] = max(hit['ib'], i_rel)
                if hit['ib'] - hit['ia'] > self.n // 2:
                    hit['ia'], hit['ib'] = c, c
            hit['lat_min'] = min(hit['lat_min'], lat)
            hit['lat_max'] = max(hit['lat_max'], lat)
            hit['r'] = max(hit['r'], r)
            hit['v_max'] = min(max(hit['v_max'], speed), 2.0)
            hit['t_moving'] = now
            hit['n'] += 1

    def _crossing(self, sw):
        ic = (sw['ia'] + sw['ib']) // 2 % self.n
        corridor = float(self.left_b[ic] + self.right_b[ic])
        lateral = sw['lat_max'] - sw['lat_min']
        along = (sw['ib'] - sw['ia']) * self.mean_ds
        return (sw['n'] >= 3 and lateral + 2.0 * sw['r'] >= self.sweep_cross_frac * corridor
                and lateral >= 0.5 * corridor - 2.0 * sw['r'] and along <= max(lateral, 0.5))

    def _sweep_gates(self, idxs, k0, tracks, s_local, speed_max):
        gates = []
        pad_k = max(1, int(math.ceil(self.hl / self.mean_ds)))
        join_k = max(1, int(round(self.gate_join / self.mean_ds)))
        pos = {int(i): k for k, i in enumerate(idxs)}
        for sw in self.sweeps:
            if not self._crossing(sw):
                continue
            ks = [pos[j % self.n] for j in range(sw['ia'], sw['ib'] + 1) if (j % self.n) in pos]
            if not ks:
                continue
            ka, kb = min(ks), max(ks)
            if kb + pad_k < k0:
                continue
            box = None
            for t in tracks:
                try:
                    i, lat = self._project_global(float(t['x']), float(t['y']))
                except (KeyError, TypeError, ValueError):
                    continue
                if self._in_sweep(sw, i, join_k):
                    box = (t, i, lat)
                    break
            gap_k = int(math.ceil(self.sweep_yield_gap / self.mean_ds))
            full = dict(ka=max(ka - pad_k, 0), kb=min(kb + pad_k, len(idxs) - 1),
                        ka_core=max(ka - pad_k - gap_k, 0), kb_core=kb,
                        intervals=[(-10.0, 10.0)], dynamic=True, pts=np.zeros((0, 2)), sweep='yield',
                        gap_k=gap_k)
            if box is None:
                if self._now - sw['t_moving'] <= self.sweep_lost_hold:
                    gates.append(full)
                    self._count('sweep_yield_lost')
                else:
                    self._count('sweep_no_track')
                continue
            t, i, lat_b = box
            r = max(float(t.get('r', 0.1)), 0.1, sw['r'])
            vx, vy = float(t.get('vx', 0.)), float(t.get('vy', 0.))
            v_lat = vx * self.normals[i, 0] + vy * self.normals[i, 1]
            v_b = max(sw['v_max'], self.sweep_move_speed)
            need = self.hw + self.obs_clear[0]
            room_l = float(self.left_b[idxs[ka:kb + 1]].min()) - self.hw - self.wall_clear[0]
            room_r = float(self.right_b[idxs[ka:kb + 1]].min()) - self.hw - self.wall_clear[0]
            free_left = room_l - (lat_b + r + need)
            free_right = (lat_b - r - need) + room_r
            if max(free_left, free_right) < 0.0:
                self._count('sweep_yield_no_lane')
                gates.append(full)
                continue
            box_pts = ob.box_outline(float(t['x']), float(t['y']), 2 * r, 2 * r, n=5)
            if free_left >= free_right:
                lane_edge = lat_b + r + self.obs_clear[0]
                toward = v_lat > 0.05
                ext = sw['lat_min']
                full['intervals'] = [(-10.0, lat_b + r)]
            else:
                lane_edge = lat_b - r - self.obs_clear[0]
                toward = v_lat < -0.05
                ext = sw['lat_max']
                full['intervals'] = [(lat_b - r, 10.0)]
            full['pts'] = box_pts
            if toward:
                t_box = max(abs(lane_edge - lat_b) - r, 0.0) / v_b
            else:
                t_box = (abs(ext - lat_b) + max(abs(lane_edge - ext) - r, 0.0)) / v_b
            v_pass = min(self.pass_speed, float(speed_max))
            t_car = max(s_local[min(kb + pad_k, len(idxs) - 1)] - s_local[k0], 0.0) / max(v_pass, 0.05) + self.pass_reserve
            if t_car < t_box:
                kk = [k for k in range(max(pos.get(i, k0) - pad_k, 0), min(pos.get(i, k0) + pad_k, len(idxs) - 1) + 1)]
                gates.append(dict(ka=min(kk), kb=max(kk), ka_core=min(kk), kb_core=max(kk),
                                  intervals=[(lat_b - r, lat_b + r)], dynamic=False, pts=box_pts,
                                  sweep='pass', pass_speed=v_pass))
                self._count('sweep_pass')
                self._note('sweep pass t_car', t_car, 't_box', t_box, 'lat_b', lat_b, 'v_lat', v_lat)
            else:
                gates.append(full)
                self._count('sweep_yield')
                self._note('sweep yield t_car', t_car, 't_box', t_box, 'lat_b', lat_b, 'v_lat', v_lat)
        return gates

    def _hold(self, idxs, info, reason, keep=None):
        off = np.zeros(len(idxs)) if keep is None else np.asarray(keep, dtype=float).copy()
        cap = np.zeros(len(idxs))
        info.append(dict(idx_a=int(idxs[0]), idx_b=int(idxs[-1]), side='hold', offset=0.,
                         obs_clear=0., wall_clear=0., feasible=False, held=False,
                         rollout=False, relax_stage=3, need_obs=0., need_wall=0.,
                         plan_obs_clear=0., speed_cap=0., reason=reason))
        self._count('no_feasible_plan')
        self._count('hold_%s' % reason)
        return idxs, off, cap, info

    def _offset_xy(self, idxs, off):
        return (self.path_xy[idxs] + self.normals[idxs] * np.asarray(off)[:, None])

    def _headings(self, xy, idxs):
        if len(xy) < 3:
            return self.heading[idxs]
        fwd = np.empty_like(xy)
        fwd[1:-1] = xy[2:] - xy[:-2]
        fwd[0] = xy[1] - xy[0]
        fwd[-1] = xy[-1] - xy[-2]
        norm = np.hypot(fwd[:, 0], fwd[:, 1])
        h = np.arctan2(fwd[:, 1], fwd[:, 0])
        bad = norm < 1e-6
        if np.any(bad):
            h[bad] = self.heading[idxs][bad]
        return h

    def _curvature(self, xy, hdg):
        if len(xy) < 3:
            return np.zeros(len(xy))
        seg = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
        dth = np.diff(np.unwrap(hdg))
        k = np.zeros(len(xy))
        k[1:] = dth / np.maximum(seg, 1e-6)
        k[0] = k[1]
        return k

    def _clearance(self, idxs, off, obs_pts, lo, hi):
        sel = np.arange(lo, hi + 1, self.stride)
        if len(sel) == 0 or sel[-1] != hi:
            sel = np.append(sel, hi)
        i = idxs[sel]
        off = np.asarray(off, dtype=float)
        xy = self._offset_xy(i, off[sel])
        e0, e1 = max(lo - 1, 0), min(hi + 2, len(idxs))
        ext = off[e0:e1].copy()
        if np.isnan(ext[0]):
            ext[0] = off[lo]
        if np.isnan(ext[-1]):
            ext[-1] = off[hi]
        yaw = self._headings(self._offset_xy(idxs[e0:e1], ext), idxs[e0:e1])
        yaw = yaw[sel - e0]
        c, sn = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        b = self._blocal
        fx = xy[:, 0:1] + c * b[None, :, 0] - sn * b[None, :, 1]
        fy = xy[:, 1:2] + sn * b[None, :, 0] + c * b[None, :, 1]
        wall = float(self.field.clearance(fx.ravel(), fy.ravel()).min())
        obs = float('inf')
        if len(obs_pts):
            op = np.asarray(obs_pts)
            dx = op[None, :, 0] - xy[:, 0:1]
            dy = op[None, :, 1] - xy[:, 1:2]
            lx = c * dx + sn * dy
            ly = -sn * dx + c * dy
            obs = float(np.hypot(np.maximum(np.abs(lx) - self.hl, 0.),
                                 np.maximum(np.abs(ly) - self.hw, 0.)).min())
        return obs, wall

    def _intervals(self, lat, split=0.1):
        lat = np.sort(np.asarray(lat, dtype=float))
        if len(lat) == 0:
            return []
        cuts = np.where(np.diff(lat) > split)[0] + 1
        return [(float(g.min()), float(g.max())) for g in np.split(lat, cuts)]

    def _project(self, pts, idxs):
        win = self.path_xy[idxs]
        d2 = ((np.asarray(pts)[:, None, :] - win[None, :, :]) ** 2).sum(axis=2)
        k = np.argmin(d2, axis=1)
        i = idxs[k]
        rel = np.asarray(pts) - self.path_xy[i]
        lat = rel[:, 0] * self.normals[i, 0] + rel[:, 1] * self.normals[i, 1]
        along = np.sqrt(np.maximum(d2[np.arange(len(k)), k] - lat ** 2, 0.))
        return k, lat, along

    def _gates(self, idxs, k0, static_pts, dynamic, age, s_local, tracks=(), speed_max=1.0):
        gates = self._sweep_gates(idxs, k0, tracks, s_local, speed_max) if self.sweeps else []
        pad_k = max(1, int(math.ceil(self.hl / self.mean_ds)))
        if len(static_pts):
            k, lat, along = self._project(static_pts, idxs)
            room = np.maximum(self.left_b[idxs[k]], self.right_b[idxs[k]]) + 0.5
            ok = (np.abs(lat) < room) & (along < 2.0 * self.mean_ds + 0.3)
            k, lat = k[ok], lat[ok]
            if len(k):
                order = np.argsort(k)
                k, lat = k[order], lat[order]
                gap = max(1, int(round(self.gate_join / self.mean_ds)))
                cuts = np.where(np.diff(k) > gap)[0] + 1
                for grp in np.split(np.arange(len(k)), cuts):
                    ka, kb = int(k[grp].min()), int(k[grp].max())
                    if kb + pad_k < k0:
                        continue
                    gates.append(dict(ka=max(ka - pad_k, 0), kb=min(kb + pad_k, len(idxs) - 1),
                                      ka_core=ka, kb_core=kb,
                                      intervals=self._intervals(lat[grp]),
                                      dynamic=False, pts=np.asarray(static_pts)[ok][grp]))
        swept = []
        for o in dynamic:
            x, y, vx, vy, r = [float(v) for v in o[:5]]
            sp = math.hypot(vx, vy)
            if sp < 0.05:
                continue
            k_now = int(np.argmin(((self.path_xy[idxs] - [x, y]) ** 2).sum(axis=1)))
            h = self.heading[idxs[k_now]]
            if (vx * math.cos(h) + vy * math.sin(h)) / sp >= self.same_dir_cos:
                continue
            ts = np.arange(0.0, self.dyn_horizon + 1e-9, self.dyn_step) + max(age, 0.)
            px = x + vx * ts
            py = y + vy * ts
            k, lat, along = self._project(np.stack([px, py], axis=1), idxs)
            room = np.maximum(self.left_b[idxs[k]], self.right_b[idxs[k]]) + 0.5
            ok = (np.abs(lat) < room) & (along < 0.3)
            if not np.any(ok):
                continue
            rr = max(r, 0.1)
            boxes = np.vstack([ob.box_outline(px[j], py[j], 2 * rr, 2 * rr, n=5) for j in np.where(ok)[0]])
            kb_, latb, alongb = self._project(boxes, idxs)
            okb = alongb < 0.3 + rr
            if not np.any(okb):
                continue
            ka, kb = int(kb_[okb].min()), int(kb_[okb].max())
            if kb + pad_k < k0:
                continue
            gates.append(dict(ka=max(ka - pad_k, 0), kb=min(kb + pad_k, len(idxs) - 1),
                              ka_core=ka, kb_core=kb,
                              intervals=[(float(latb[okb].min()), float(latb[okb].max()))],
                              dynamic=True, pts=boxes))
            swept.append(len(gates) - 1)
        if self.lead_enable:
            for t in tracks:
                lead = self._lead_gate(idxs, k0, s_local, t, speed_max, pad_k)
                if lead is not None:
                    gates.append(lead)
                    break
        gates.sort(key=lambda g: g['ka'])
        merged = []
        for g in gates:
            if merged and g['ka'] <= merged[-1]['kb']:
                m = merged[-1]
                m['kb'] = max(m['kb'], g['kb'])
                m['kb_core'] = max(m['kb_core'], g['kb_core'])
                m['ka_core'] = min(m['ka_core'], g['ka_core'])
                m['intervals'] += g['intervals']
                m['dynamic'] = m['dynamic'] or g['dynamic']
                m['lead'] = bool(m.get('lead')) or bool(g.get('lead'))
                m['pts'] = np.vstack([m['pts'], g['pts']])
                if g.get('sweep') == 'yield' or m.get('sweep') == 'yield':
                    m['sweep'] = 'yield'
                    m['gap_k'] = max(m.get('gap_k') or 0, g.get('gap_k') or 0)
                    m['ka_core'] = min(m['ka_core'], g['ka_core'])
                elif g.get('sweep') == 'pass':
                    m['sweep'] = 'pass'
                    m['pass_speed'] = min(m.get('pass_speed', 9.), g['pass_speed'])
            else:
                merged.append(dict(g))
        return merged[:self.max_gates]

    def _lead_gate(self, idxs, k0, s_local, obj, speed_max, pad_k):
        if not self.lead_enable or self._now < self.lead_quiet_until:
            return None
        try:
            x, y = float(obj['x']), float(obj['y'])
            vx, vy = float(obj.get('vx', 0.0)), float(obj.get('vy', 0.0))
            r = max(float(obj.get('r', 0.1)), 0.1)
            moved = float(obj.get('disp', 0.0))
        except (KeyError, TypeError, ValueError):
            return None
        if not all(math.isfinite(v) for v in (x, y, vx, vy, r, moved)):
            return None
        if bool(obj.get('static', False)) or moved < self.lead_min_disp:
            return None
        sp = math.hypot(vx, vy)
        v_use = float(speed_max)
        if sp < self.sweep_move_speed or sp > self.lead_speed_frac * v_use:
            return None
        gain = v_use - sp
        if gain < self.lead_gain_min:
            return None
        h = self.heading[idxs[int(np.argmin(((self.path_xy[idxs] - [x, y]) ** 2).sum(axis=1)))]]
        if (vx * math.cos(h) + vy * math.sin(h)) / sp < self.same_dir_cos:
            return None
        k_now = int(np.argmin(((self.path_xy[idxs] - [x, y]) ** 2).sum(axis=1)))
        ahead = float(s_local[k_now] - s_local[k0])
        passing = self._now < self.lead_pass_until
        if ahead > self.lead_range or ahead <= -(self.hl + self.lead_reserve):
            return None
        rr = max(r, 0.1) + self.lead_pad
        if ahead < self.lead_min_ahead and not passing:
            if ahead <= 0.0:
                return None
            self._lead_backoff(idxs, k_now, sp, rr)
            return None
        t_pass = min((ahead + 2.0 * self.hl + self.lead_reserve) / gain, self.lead_horizon)
        _, lat_now = self._project_global(x, y)
        ts = np.arange(0.0, t_pass + 1e-9, self.dyn_step)
        steps = np.unique(np.minimum(k_now + np.round(sp * ts / self.mean_ds).astype(int),
                                     len(idxs) - 1))
        spots = self.path_xy[idxs[steps]] + self.normals[idxs[steps]] * lat_now
        heads = self.heading[idxs[steps]]
        boxes = np.vstack([ob.footprint(spots[j, 0], spots[j, 1], float(heads[j]),
                                        2 * rr, 2 * rr, n_side=4)
                           for j in range(len(spots))])
        k, lat, along = self._project(boxes, idxs)
        room = np.maximum(self.left_b[idxs[k]], self.right_b[idxs[k]]) + 0.5
        ok = (along < 0.3 + rr) & (np.abs(lat) < room)
        if not np.any(ok):
            return None
        ka, kb = int(k[ok].min()), int(k[ok].max())
        if kb + pad_k < k0 or (ka <= k0 and not passing):
            return None
        hold_k = (0 if self.lead_hold_ahead <= 0.0
                  else int(math.ceil((self.lead_hold_ahead + self.return_m) / self.mean_ds)))
        gate = dict(ka=max(ka - pad_k, 0), kb=min(kb + pad_k + hold_k, len(idxs) - 1),
                    ka_core=ka, kb_core=kb,
                    intervals=self._intervals(lat[ok]),
                    dynamic=True, pts=boxes[ok], lead=True,
                    pass_speed=(min(v_use, self.lead_pass_speed) if self.lead_pass_speed > 0.0
                                else v_use))
        span = idxs[gate['ka']:gate['kb'] + 1]
        if self.lead_kappa_max > 0.0 and float(np.abs(self.kappa[span]).max()) > self.lead_kappa_max:
            self._count('lead_corner')
            return None
        cands, _, _ = self._candidates(gate, idxs, self.obs_clear[0] + self.lead_room_slack,
                                       self.wall_clear[0])
        if len(cands) == 0:
            self._count('lead_no_lane')
            return None
        self._count('lead_gate')
        self.lead_gate_active = True
        self.lead_pass_until = self._now + self.lead_hold_s
        return gate

    def _lead_backoff(self, idxs, k_now, sp, rr):
        if not self.lead_backoff_enable:
            return
        i = int(idxs[k_now])
        need = self.hw + self.obs_clear[0] + rr + self.wall_clear[0]
        if max(float(self.left_b[i]), float(self.right_b[i])) < need:
            self._count('lead_backoff_no_room')
            return
        if self.lead_backoff_since is None:
            self.lead_backoff_since = self._now
        elif self._now - self.lead_backoff_since > self.lead_backoff_max_s:
            self._count('lead_backoff_expired')
            self.lead_quiet_until = self._now + self.lead_cooldown
            self.lead_backoff_since = None
            return
        self.lead_backoff_cap = max(sp - self.lead_backoff_drop, self.lead_backoff_floor)
        self._count('lead_backoff')

    def _candidates(self, gate, idxs, need_obs, need_wall):
        span = idxs[gate['ka']:gate['kb'] + 1]
        room_l = float(self.left_b[span].min()) - self.hw - need_wall
        room_r = float(self.right_b[span].min()) - self.hw - need_wall
        if room_l < -room_r:
            return np.zeros(0), room_l, room_r
        values = np.arange(math.ceil(-room_r / self.d_step - 1e-9),
                           math.floor(room_l / self.d_step + 1e-9) + 1) * self.d_step
        if len(values) == 0:
            return values, room_l, room_r
        keep = interval_filter(values, gate['intervals'], self.hw + need_obs)
        return values[keep], room_l, room_r

    def _segment(self, s_local, k_from, k_to, d_from, dd_from, d_to, k_hold_to, frac):
        n = k_hold_to + 1
        prof = np.full(n, np.nan)
        if k_to <= k_from:
            return None
        total = s_local[k_to] - s_local[k_from]
        L = max(total * frac, 1e-3)
        s_start = s_local[k_to] - L
        if frac < 0.999 and (abs(dd_from) > 0.05 or L < self.transition_min):
            return None
        s = s_local[k_from:k_hold_to + 1]
        coeffs = quintic_coeffs(d_from, dd_from, d_to, L)
        vals = quintic_eval(coeffs, np.clip(s - s_start, 0.0, L))
        vals[s < s_start] = d_from
        vals[s >= s_local[k_to]] = d_to
        prof[k_from:] = vals
        return prof

    def smooth_rejoin(self, start_idx, n_ahead, n_back, obs, prev_offset, pose, kappa,
                      speed_max, cfg, was_active):
        index = int(start_idx) % self.n
        normal = self.normals[index]
        lat = float(np.dot(np.asarray(pose[:2]) - self.path_xy[index], normal))
        prev_here = float(prev_offset[index])
        if not was_active and abs(lat - prev_here) < float(cfg.get('trigger_lat_err_m', 0.35)):
            return None
        heading = float(self.heading[index])
        yaw_error = math.atan2(math.sin(pose[2] - heading), math.cos(pose[2] - heading))
        heading_limit = float(cfg.get('clear_heading_err_rad', 0.25))
        if was_active and abs(lat) < 0.05 and abs(prev_here) <= 0.02 and abs(yaw_error) <= heading_limit:
            return None

        deadline = time.monotonic() + self.budget_s
        idxs = (index + np.arange(-n_back, n_ahead)) % self.n
        k0 = n_back
        prev = np.asarray(prev_offset)[idxs]
        speed = min(speed_max, float(cfg.get('speed_mps', 0.3)))
        obs_margin = float(cfg.get('obstacle_clear_m', 0.10))
        wall_margin = float(cfg.get('footprint_clear_m', 0.03))
        lat_limit = float(cfg.get('clear_lat_err_m', 0.15))
        span = np.r_[0., np.cumsum(self.ds[idxs[:-1]])]
        span -= span[k0]
        k_end = min(len(idxs) - 2, int(np.searchsorted(span, float(cfg.get('search_ahead_m', 3.0)),
                                                       side='right')) - 1)
        before, after = (index - 1) % self.n, (index + 1) % self.n
        pair = self.path_xy[[before, after]] + lat * self.normals[[before, after]]
        derivative = (pair[1] - pair[0]) / (self.ds[before] + self.ds[index])
        forward = np.array([math.cos(heading), math.sin(heading)])
        slope = float(np.dot(derivative, forward) * math.tan(yaw_error) - np.dot(derivative, normal))
        if self.checker is not None and speed > 0.0 and abs(yaw_error) < math.pi / 2.0:
            ends = [min(k_end, int(np.searchsorted(span, scale * self.return_m)))
                    for scale in (1., 1.5, 2., 2.5)]
            prev_end = np.flatnonzero(np.abs(prev[k0:]) > 1e-6)
            candidates = []
            if (was_active and len(prev_end) and abs(lat - prev[k0]) <= self.anchor_tol
                    and k0 + prev_end[-1] + 1 <= k_end):
                candidates.append((int(k0 + prev_end[-1] + 1), prev))
            candidates.extend((end, None) for end in dict.fromkeys(ends) if end > k0 + 1)
            for end, off in candidates:
                if time.monotonic() >= deadline:
                    break
                if off is None:
                    off = self._segment(span, k0, end, lat, slope, 0.0, len(idxs) - 1, 1.0)
                    off[:k0] = lat + slope * span[:k0]
                check_end = min(len(idxs) - 1, int(np.searchsorted(span, span[end] + 0.4)))
                lo = max(0, k0 - 1)
                xy = self._offset_xy(idxs[lo:check_end + 1], off[lo:check_end + 1])
                hd = self._headings(xy, idxs[lo:check_end + 1])
                if np.abs(self._curvature(xy, hd)).max() > self.kappa_phys * self.kappa_frac:
                    continue
                oc, wc = self._clearance(idxs, off, obs, k0, check_end)
                if oc < obs_margin or wc < wall_margin:
                    continue
                full = np.zeros(self.n)
                full[idxs] = off
                travel = float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum())
                horizon = min(float(cfg.get('rollout_horizon_s', 5.0)), (travel + 0.3) / speed)
                traj = self.checker.rollout_fast(pose, speed, kappa, full, horizon=horizon,
                                                 start_idx=index, deadline=deadline, avoiding=True)
                if traj is None:
                    break
                states = np.asarray(traj)
                delta = states[:, 1:3] - self.path_xy[idxs[end]]
                err = states[:, 3] - self.heading[idxs[end]]
                if not np.any((np.linalg.norm(delta, axis=1) <= lat_limit)
                              & (np.abs(np.arctan2(np.sin(err), np.cos(err))) <= heading_limit)):
                    continue
                roc, rwc = self.checker.clearances(traj, obs, stride=1)
                if roc < obs_margin or rwc < wall_margin or time.monotonic() >= deadline:
                    continue
                self._count('smooth_rejoin')
                item = dict(idx_a=index, idx_b=int(idxs[end]), side='rejoin', offset=lat,
                            obs_clear=min(oc, roc), wall_clear=min(wc, rwc), feasible=True,
                            rollout=True, plan_obs_clear=oc, speed_cap=speed, smooth_rejoin=True)
                return idxs, off, np.full(len(idxs), speed), [item]

        info = []
        result = self._hold(idxs, info, 'smooth_rejoin_budget' if time.monotonic() >= deadline
                            else 'smooth_rejoin_geometry', prev)
        info[0]['smooth_rejoin'] = True
        return result

    def plan(self, *args, **kwargs):
        self.lead_backoff_cap = None
        self.lead_gate_active = False
        out = self._plan_once(*args, **kwargs)
        if self.lead_gate_active and float(np.max(out[2])) <= 1e-6:
            self.lead_quiet_until = self._now + self.lead_cooldown
            self.lead_backoff_since = None
            self._count('lead_gate_withdrawn')
            self.lead_backoff_cap = None
            self.lead_gate_active = False
            out = self._plan_once(*args, **kwargs)
        if self.lead_gate_active:
            self.lead_backoff_since = None
            self.lead_pass_events += 1
        if self.lead_backoff_cap is not None:
            out = (out[0], out[1], np.minimum(out[2], float(self.lead_backoff_cap)), out[3])
        return out

    def _plan_once(self, start_idx, n_ahead, n_back, obs_pts, prev_offset, speed_max,
             pose=None, v=0.0, kappa0=0.0, prev_cap=None, static_obs=None,
             dynamic_obstacles=(), obstacle_age=0., initial_lat_i=0., dynamic_tracks=(), now=None,
             wall_obs=()):
        started = time.monotonic()
        now = started if now is None else float(now)
        self._now = now
        self._update_sweeps(dynamic_tracks, now)
        deadline = started + self.budget_s
        idxs = (int(start_idx) + np.arange(-int(n_back), int(n_ahead))) % self.n
        n_win = len(idxs)
        k0 = int(n_back)
        info = []
        statics = obs_pts if static_obs is None else static_obs
        statics = np.asarray(statics, dtype=float).reshape(-1, 2)
        dyn = [tuple(float(x) for x in o) for o in dynamic_obstacles]
        if len(statics) and dyn:
            keep = []
            for o in dyn:
                if not all(math.isfinite(x) for x in o):
                    keep.append(o)
                    continue
                near = np.hypot(statics[:, 0] - o[0], statics[:, 1] - o[1]).min()
                if near > self.static_coincide:
                    keep.append(o)
                else:
                    self._count('dynamic_treated_static')
            dyn = keep
        walls = np.asarray(wall_obs, dtype=float).reshape(-1, 2)
        finite = (np.isfinite(statics).all() and np.isfinite(walls).all()
                  and all(all(math.isfinite(x) for x in o) for o in dyn)
                  and math.isfinite(float(v)) and math.isfinite(float(kappa0))
                  and (pose is None or all(math.isfinite(float(x)) for x in pose)))
        if not finite:
            return self._hold(idxs, info, 'nonfinite_input')
        ds_win = self.ds[idxs]
        s_local = np.concatenate([[0.0], np.cumsum(ds_win[:-1])])
        s_local = s_local - s_local[k0]
        prev = np.asarray(prev_offset, dtype=float)[idxs]
        prev_active = bool(np.any(np.abs(prev) > 0.02))

        gate_statics = statics
        if len(walls):
            statics = np.vstack((statics, walls))
            centered_clear = self._clearance(idxs, np.zeros(n_win), walls, k0, n_win - 1)[0]
            previous_clear = self._clearance(idxs, prev, walls, k0, n_win - 1)[0] if prev_active else centered_clear
            if min(centered_clear, previous_clear) < self.obs_clear[0]:
                gate_statics = statics
        gates = self._gates(idxs, k0, gate_statics, dyn, obstacle_age, s_local, dynamic_tracks, speed_max)
        if not gates and not prev_active:
            self.blocked_since = None
            self.last_side = 0.0
            self.last_plan_ms = 1000.0 * (time.monotonic() - started)
            return idxs, np.zeros(n_win), np.full(n_win, float(speed_max)), info

        if pose is not None:
            i0 = idxs[k0]
            lat = float((pose[0] - self.path_xy[i0, 0]) * self.normals[i0, 0]
                        + (pose[1] - self.path_xy[i0, 1]) * self.normals[i0, 1])
            he = math.atan2(math.sin(pose[2] - self.heading[i0]), math.cos(pose[2] - self.heading[i0]))
            dd_meas = math.tan(max(-1.2, min(1.2, he)))
        else:
            lat, dd_meas = 0.0, 0.0
        d0, dd0 = lat, dd_meas
        anchored = False
        if prev_active and abs(lat - prev[k0]) <= self.anchor_tol and 0 < k0 < n_win - 1:
            d0 = float(prev[k0])
            dd0 = float((prev[k0 + 1] - prev[k0 - 1]) / max(s_local[k0 + 1] - s_local[k0 - 1], 1e-6))
            anchored = True
        if not gates and abs(prev[k0]) <= 0.02 and abs(d0) < 0.05 and abs(dd0) < 0.1:
            self.blocked_since = None
            self.last_side = 0.0
            return idxs, np.zeros(n_win), np.full(n_win, float(speed_max)), info

        def pts_for(group):
            parts = [statics] + [g['pts'] for g in group if g['dynamic']]
            return (np.vstack([p for p in parts if len(p)]) if any(len(p) for p in parts)
                    else np.zeros((0, 2)))

        gates_full = gates
        gates_base = [g for g in gates if not g.get('lead')]
        check_full = pts_for(gates_full)
        check_base = check_full if len(gates_base) == len(gates_full) else pts_for(gates_base)
        gates, check_pts = gates_full, check_full

        stages = list(range(len(self.obs_clear)))
        creep_ok = (self.blocked_since is not None
                    and time.monotonic() - self.blocked_since >= self.restart_after)
        if creep_ok:
            stages.append(3)
        slopes = [dd0]
        for alt in (max(-self.slope_cap, min(self.slope_cap, dd0)), 0.0):
            if all(abs(alt - x) > 1e-6 for x in slopes):
                slopes.append(alt)
        best = None
        for stage in stages:
            if time.monotonic() >= deadline:
                self._count('budget_exhausted')
                break
            if stage == 3:
                need_obs, need_wall, v_stage = self.creep_obs, self.creep_wall, self.creep
                self.kappa_max = self.kappa_phys * 1.05
                self._count('tried_creep')
            else:
                need_obs, need_wall = self.obs_clear[stage], self.wall_clear[stage]
                v_stage = min(self.stage_speed[stage], float(speed_max))
                self.kappa_max = self.kappa_phys * (self.kappa_frac if stage == 0 else 1.0)
                self._count('tried%d' % stage)
            if stage == 0:
                gates, check_pts = gates_full, check_full
            elif len(gates) != len(gates_base):
                gates, check_pts = gates_base, check_base
                self.lead_gate_active = False
                self._count('lead_dropped_for_relaxed_margin')
            if anchored and stage < 3:
                result = self._committed(idxs, k0, s_local, prev, gates, check_pts, statics, dyn,
                                         obstacle_age, need_obs, need_wall, v_stage, speed_max,
                                         pose, v, kappa0, deadline, stage)
                if result is not None:
                    best = result
                    self._count('committed%d' % stage)
                    break
            for slope in slopes:
                result = self._search(idxs, k0, s_local, d0, slope, gates, check_pts, statics, dyn,
                                      obstacle_age, need_obs, need_wall, v_stage, speed_max,
                                      pose, v, kappa0, deadline, stage)
                if result is not None:
                    best = result
                    if abs(slope - dd0) > 1e-6:
                        self._count('slope_relaxed')
                    break
            if best is not None:
                break
        self.last_plan_ms = 1000.0 * (time.monotonic() - started)
        if best is None:
            if self.blocked_since is None:
                self.blocked_since = time.monotonic()
            keep = prev if (prev_active and np.isfinite(prev).all()) else None
            if keep is not None:
                self._count('hold_keeps_previous_line')
            return self._hold(idxs, info, 'no_candidate_%s' % ('budget' if time.monotonic() >= deadline else 'geometry'), keep)
        off, cap, items = best
        if max((int(it.get('relax_stage', 0)) for it in items), default=0) < 3:
            self.blocked_since = None
        elif self.blocked_since is None:
            self.blocked_since = time.monotonic()
        info.extend(items)
        sides = [it['offset'] for it in items if abs(it['offset']) > 0.02]
        self.last_side = float(np.sign(sides[0])) if sides else 0.0
        return idxs, off, cap, info

    def _committed(self, idxs, k0, s_local, prev, gates, check_pts, statics, dyn, age,
                   need_obs, need_wall, v_stage, speed_max, pose, v, kappa0, deadline, stage):
        n_win = len(idxs)
        prof = np.asarray(prev, dtype=float).copy()
        if not np.isfinite(prof).all():
            return None
        xy = self._offset_xy(idxs[max(k0 - 1, 0):], prof[max(k0 - 1, 0):])
        kap = self._curvature(xy, self._headings(xy, idxs[max(k0 - 1, 0):]))
        if np.abs(kap[1:]).max() > self.kappa_phys:
            self._note('stage', stage, 'committed kappa', float(np.abs(kap[1:]).max()))
            return None
        oc, wc = self._clearance(idxs, prof, check_pts, k0, n_win - 1)
        if oc < need_obs or wc < need_wall:
            self._note('stage', stage, 'committed clear obs', oc, 'wall', wc)
            return None
        for g in gates:
            if g['dynamic']:
                cands, _, _ = self._candidates(g, idxs, need_obs, need_wall)
                if len(cands) == 0:
                    self._note('stage', stage, 'committed dropped for a dynamic gate')
                    return None
            if g.get('sweep') == 'pass':
                self._note('stage', stage, 'committed dropped for a sweep pass gate')
                return None
        items = []
        for g in gates:
            d_hold = float(prof[min(max(g['ka_core'], 0), n_win - 1)])
            items.append(dict(idx_a=int(idxs[g['ka']]), idx_b=int(idxs[g['kb']]),
                              side='left' if d_hold > 1e-9 else 'right' if d_hold < -1e-9 else 'straight',
                              offset=d_hold, obs_clear=oc, wall_clear=wc, feasible=True, held=True,
                              rollout=False, relax_stage=stage, need_obs=need_obs,
                              need_wall=need_wall, plan_obs_clear=oc, dynamic=bool(g['dynamic']),
                              n_points=int(len(g['pts'])), sweep=g.get('sweep'),
                              lead=bool(g.get('lead')),
                              pass_speed=g.get('pass_speed')))
        cap = self._caps(idxs, k0, s_local, prof, items, None, v_stage, speed_max, stage)
        if self.checker is not None and pose is not None:
            if time.monotonic() >= deadline:
                return None
            full = np.zeros(self.n)
            full[idxs] = prof
            vv = max(float(v), 0.15)
            hz = self.checker.horizon_for(float(s_local[-1]), vv)
            traj = self.checker.rollout_fast(pose, vv, kappa0, full, horizon=hz,
                                             start_idx=int(idxs[k0]), deadline=deadline)
            if traj is None:
                return None
            roc, rwc = self.checker.clearances(traj, statics, dynamic_obstacles=dyn, age=age,
                                               predict=getattr(self.checker, 'predictor', None))
            if roc < max(need_obs - self.rollout_slack, self.creep_obs) or rwc < max(need_wall - 0.02, 0.0):
                self._note('stage', stage, 'committed rollout obs', roc, 'wall', rwc)
                return None
            for it in items:
                it['rollout'] = True
                it['obs_clear'] = min(it['obs_clear'], roc)
                it['wall_clear'] = min(it['wall_clear'], rwc)
        for it in items:
            it['speed_cap'] = float(cap[k0])
        return prof, cap, items

    def _search(self, idxs, k0, s_local, d0, dd0, gates, check_pts, statics, dyn, age,
                need_obs, need_wall, v_stage, speed_max, pose, v, kappa0, deadline, stage):
        n_win = len(idxs)
        yield_k = None
        self._yield_gap_k = None
        self._yield_sweep = False
        active = []
        for g in gates:
            cands, room_l, room_r = self._candidates(g, idxs, need_obs, need_wall)
            g = dict(g, cands=cands, room_l=room_l, room_r=room_r)
            if len(cands) == 0:
                if g['dynamic']:
                    yield_k = g['ka']
                    self._yield_sweep = g.get('sweep') == 'yield'
                    self._yield_gap_k = g.get('gap_k')
                    break
                self._count('gate_no_candidate%d' % stage)
                self._note('stage', stage, 'gate has no 1-D candidate', g['ka'], g['kb'], g['intervals'])
                return None
            if g['ka'] <= k0 + 1 and g['kb'] >= k0:
                g['inside'] = True
            active.append(g)
            if g.get('sweep') == 'yield' and not g.get('inside'):
                yield_k = g['ka']
                self._yield_sweep = True
                self._yield_gap_k = g.get('gap_k')
                break
        beams = [dict(k=k0, d=d0, dd=dd0, prof=np.full(n_win, np.nan), cost=0.0, items=[],
                      min_obs=float('inf'), min_wall=float('inf'))]
        beams[0]['prof'][k0] = d0
        if k0 > 0:
            beams[0]['prof'][:k0] = d0
        for g in active:
            if yield_k is not None and g['ka'] > yield_k:
                break
            next_beams = []
            for b in beams:
                if time.monotonic() >= deadline:
                    return None
                k_from = b['k']
                k_to = max(g['ka_core'], k_from + 1)
                if g.get('inside') or k_to - k_from < 2:
                    targets = ((min(k_from + 1, n_win - 1), 1.0, False),)
                else:
                    targets = [(k_to, 1.0, False), (k_to, 0.6, False)]
                    if self.late_transition and g['kb_core'] - k_from >= 4 and g['kb_core'] > k_to:
                        targets.append((min(g['kb_core'], n_win - 1), 1.0, True))
                order = np.argsort([abs(c - b['d']) + (self.side_switch_cost if self.last_side * c < -1e-9 else 0.)
                                    + self.wall_cost * max(0., self.wall_ref - min(g['room_l'] - c, g['room_r'] + c))
                                    for c in g['cands']])
                trials = [(float(g['cands'][ci]), False) for ci in order[:6]]
                if all(abs(c - b['d']) > 1e-9 for c, _ in trials) and abs(b['dd']) < 0.35:
                    trials.append((float(b['d']), True))
                produced = 0
                for late_pass in (False, True):
                    if late_pass and (produced or not any(t[2] for t in targets)):
                        break
                    for d_to, hold_cur in trials:
                        for k_to, frac, late in targets:
                            if late != late_pass:
                                continue
                            extra = 0.05 if late else 0.0
                            if g.get('inside') or hold_cur:
                                if abs(d_to - b['d']) > self.d_step * 2.5:
                                    self._note('stage', stage, 'inside skip d', d_to, 'from', b['d'])
                                    continue
                                seg = np.full(g['kb'] + 1, np.nan)
                                seg[k_from:] = b['d']
                                d_to = b['d']
                                if hold_cur:
                                    self._count('hold_current_tried')
                            else:
                                seg = self._segment(s_local, k_from, k_to, b['d'], b['dd'], d_to,
                                                    g['kb'], frac)
                            if seg is None:
                                self._note('stage', stage, 'segment none d', d_to, 'frac', frac)
                                continue
                            prof = b['prof'].copy()
                            prof[k_from:g['kb'] + 1] = seg[k_from:g['kb'] + 1]
                            lo = max(k_from - 1, 0)
                            xy = self._offset_xy(idxs[lo:g['kb'] + 1], prof[lo:g['kb'] + 1])
                            hd = self._headings(xy, idxs[lo:g['kb'] + 1])
                            kap = self._curvature(xy, hd)
                            if np.abs(kap[1:]).max() > self.kappa_max:
                                self.kappa_reject += 1
                                self._note('stage', stage, 'kappa reject d', d_to, 'frac', frac, 'k', float(np.abs(kap[1:]).max()))
                                continue
                            oc, wc = self._clearance(idxs, prof, check_pts, k_from, g['kb'])
                            if oc < need_obs + extra or wc < need_wall + extra:
                                self._note('stage', stage, 'clear reject d', d_to, 'frac', frac, 'obs', oc, 'wall', wc)
                                continue
                            produced += 1
                            if late:
                                self._count('late_transition_used')
                            cost = (b['cost'] + abs(d_to) * (s_local[g['kb']] - s_local[k_from])
                                    + 0.5 * float((kap[1:] ** 2).sum()) * self.mean_ds
                                    + (self.side_switch_cost if self.last_side * d_to < -1e-9 else 0.)
                                    + max(0., self.clear_ref - oc)
                                    + self.wall_cost * max(0., self.wall_ref - wc))
                            items = b['items'] + [dict(idx_a=int(idxs[g['ka']]), idx_b=int(idxs[g['kb']]),
                                                       side='left' if d_to > 1e-9 else 'right' if d_to < -1e-9 else 'straight',
                                                       offset=d_to, obs_clear=oc, wall_clear=wc,
                                                       feasible=True, held=False, rollout=False,
                                                       relax_stage=stage, need_obs=need_obs,
                                                       need_wall=need_wall, plan_obs_clear=oc,
                                                       room_l=g['room_l'], room_r=g['room_r'],
                                                       dynamic=bool(g['dynamic']), n_points=int(len(g['pts'])),
                                                       sweep=g.get('sweep'), lead=bool(g.get('lead')),
                                                       pass_speed=g.get('pass_speed'))]
                            if hold_cur:
                                self._count('hold_current_used')
                            next_beams.append(dict(k=max(g['kb_core'], k_from + 1), d=d_to, dd=0.0, prof=prof, cost=cost,
                                                   items=items, min_obs=min(b['min_obs'], oc),
                                                   min_wall=min(b['min_wall'], wc)))
            if not next_beams and g.get('sweep') == 'yield' and yield_k is not None:
                gap_k = self._yield_gap_k or int(math.ceil(self.yield_gap / self.mean_ds))
                k_stop = max(yield_k - gap_k, k0)
                kept = []
                for b in beams:
                    prof = b['prof'].copy()
                    prof[b['k']:] = b['d']
                    oc, wc = self._clearance(idxs, prof, check_pts, b['k'], min(max(k_stop, b['k']), n_win - 1))
                    if oc >= need_obs and wc >= need_wall:
                        kept.append(dict(b, prof=prof, k=max(k_stop, b['k'])))
                if kept:
                    self._count('sweep_yield_hold%d' % stage)
                    beams = kept
                    break
            if not next_beams:
                self._count('gate_blocked%d' % stage)
                return None
            next_beams.sort(key=lambda bb: bb['cost'])
            beams = next_beams[:self.beam]
        finals = []
        for b in beams:
            if time.monotonic() >= deadline:
                return None
            prof = b['prof'].copy()
            k_from = b['k']
            if yield_k is not None:
                prof[k_from:] = b['d']
                gap_k = self._yield_gap_k or int(math.ceil(self.yield_gap / self.mean_ds))
                k_stop = min(max(yield_k - gap_k, k0), n_win - 1)
                oc, wc = self._clearance(idxs, prof, check_pts, min(k_from, k_stop), k_stop)
                if oc < self.creep_obs or wc < self.creep_wall:
                    self._note('stage', stage, 'yield hold clear obs', oc, 'wall', wc)
                    continue
            elif abs(b['d']) > 1e-9 or abs(b['dd']) > 1e-6:
                k_end = n_win - 1
                pad_k = max(1, int(math.ceil(self.hl / self.mean_ds)))
                ok = False
                for delay in (0, pad_k, 2 * pad_k, 4 * pad_k):
                    for scale in (1.0, 1.5):
                        if time.monotonic() >= deadline:
                            return None
                        k_start = k_from + delay
                        want = int(round(scale * self.return_m / self.mean_ds))
                        k_to = min(k_start + max(want, 2), k_end)
                        if yield_k is not None:
                            k_to = min(k_to, max(yield_k - 1, k_start + 1))
                        if k_to <= k_start + 1 or k_start >= k_end:
                            continue
                        seg = self._segment(s_local, k_start, k_to, b['d'], 0.0 if delay else b['dd'],
                                            0.0, k_end, 1.0)
                        if seg is None:
                            self._note('stage', stage, 'return segment none delay', delay, 'scale', scale)
                            continue
                        trial = prof.copy()
                        trial[k_from:k_start] = b['d']
                        trial[k_start:] = seg[k_start:]
                        lo = max(k_from - 1, 0)
                        xy = self._offset_xy(idxs[lo:], trial[lo:])
                        kap = self._curvature(xy, self._headings(xy, idxs[lo:]))
                        if np.abs(kap[1:]).max() > self.kappa_max:
                            self._note('stage', stage, 'return kappa', float(np.abs(kap[1:]).max()), 'delay', delay, 'scale', scale)
                            continue
                        oc, wc = self._clearance(idxs, trial, check_pts, k_from, k_end)
                        if oc >= need_obs and wc >= need_wall:
                            prof = trial
                            ok = True
                            break
                        self._note('stage', stage, 'return clear obs', oc, 'wall', wc, 'delay', delay, 'scale', scale)
                    if ok:
                        break
                if not ok:
                    prof[k_from:] = b['d']
                    oc, wc = self._clearance(idxs, prof, check_pts, k_from, n_win - 1)
                    self._note('stage', stage, 'return failed, hold d', b['d'], 'obs', oc, 'wall', wc)
                    if oc < need_obs or wc < need_wall:
                        continue
            else:
                prof[k_from:] = 0.0
            prof = np.where(np.isnan(prof), 0.0, prof)
            finals.append((b['cost'], b, prof))
        if not finals:
            self._count('return_blocked%d' % stage)
            return None
        finals.sort(key=lambda t: t[0])
        for cost, b, prof in finals[:max(1, self.rollout_candidates)]:
            cap = self._caps(idxs, k0, s_local, prof, b['items'], yield_k, v_stage, speed_max, stage)
            items = [dict(it) for it in b['items']]
            if self.checker is not None and pose is not None:
                if time.monotonic() >= deadline:
                    return None
                full = np.zeros(self.n)
                full[idxs] = prof
                reach = float(s_local[-1])
                vv = max(float(v), 0.15)
                hz = self.checker.horizon_for(reach, vv)
                stop_now = False
                if yield_k is not None:
                    gap_k = self._yield_gap_k or int(math.ceil(self.yield_gap / self.mean_ds))
                    s_stop = float(s_local[min(max(yield_k - gap_k, k0), n_win - 1)])
                    stop_now = s_stop <= 0.3 and self._yield_sweep
                    hz = min(hz, max(0.5, s_stop / vv))
                if stop_now:
                    traj = None
                    oc, wc = self._clearance(idxs, prof, check_pts, k0, k0)
                    self._count('yield_stop_now')
                else:
                    traj = self.checker.rollout_fast(pose, vv, kappa0, full, horizon=hz,
                                                     start_idx=int(idxs[k0]), deadline=deadline)
                    if traj is None:
                        self._count('rollout_timeout')
                        return None
                    oc, wc = self.checker.clearances(traj, statics, dynamic_obstacles=dyn, age=age,
                                             predict=getattr(self.checker, 'predictor', None))
                if oc < max(need_obs - self.rollout_slack, self.creep_obs) or wc < max(need_wall - 0.02, 0.0):
                    self._count('rollout_reject%d' % stage)
                    self._note('stage', stage, 'rollout reject obs', oc, 'wall', wc, 'need', need_obs, need_wall)
                    continue
                for it in items:
                    it['rollout'] = True
                    it['obs_clear'] = min(it['obs_clear'], oc)
                    it['wall_clear'] = min(it['wall_clear'], wc)
            for it in items:
                it['speed_cap'] = float(cap[k0])
            if yield_k is not None:
                items.append(dict(idx_a=int(idxs[yield_k]), idx_b=int(idxs[-1]), side='yield',
                                  offset=0., obs_clear=0., wall_clear=0., feasible=True, held=False,
                                  rollout=False, relax_stage=stage, need_obs=need_obs,
                                  need_wall=need_wall, plan_obs_clear=0., speed_cap=0.,
                                  reason='dynamic_sweep_blocks_corridor'))
                self._count('yield')
            self._count('stage%d' % stage)
            return prof, cap, items
        return None

    def _caps(self, idxs, k0, s_local, prof, items, yield_k, v_stage, speed_max, stage):
        n_win = len(idxs)
        cap = np.full(n_win, float(speed_max))
        xy = self._offset_xy(idxs, prof)
        kap = np.abs(self._curvature(xy, self._headings(xy, idxs)))
        moving = np.abs(prof) > 0.02
        region = moving.copy()
        pad_k = max(1, int(math.ceil(self.hl / self.mean_ds)))
        pos = {int(i): k for k, i in enumerate(idxs)}
        for it in items:
            ka, kb = pos.get(int(it['idx_a'])), pos.get(int(it['idx_b']))
            if ka is not None and kb is not None and kb >= ka:
                region[max(ka - pad_k, 0):min(kb + pad_k, n_win - 1) + 1] = True
        if np.any(region):
            lo, hi = int(np.argmax(region)), int(n_win - 1 - np.argmax(region[::-1]))
            floor = min(self.speed_floor, v_stage)
            clear = min([it['obs_clear'] for it in items], default=float('inf'))
            frac = min(max(clear / max(self.clear_ref, 1e-3), 0.), 1.) if math.isfinite(clear) else 1.
            seg_cap = min(floor + (float(speed_max) - floor) * frac, v_stage)
            cap[lo:hi + 1] = np.minimum(cap[lo:hi + 1], seg_cap)
        with np.errstate(divide='ignore'):
            v_curv = np.sqrt(self.a_lat / np.maximum(kap, 1e-6))
        cap = np.minimum(cap, np.where(moving, v_curv, cap))
        for it in items:
            if it.get('dynamic') and not it.get('lead'):
                cap[:] = np.minimum(cap, v_stage)
            if it.get('lead') and it.get('pass_speed'):
                cap[:] = np.minimum(cap, float(it['pass_speed']))
            if it.get('sweep') == 'pass' and it.get('pass_speed'):
                cap[:] = np.minimum(cap, float(it['pass_speed']))
        if yield_k is not None:
            gap_k = self._yield_gap_k or int(math.ceil(self.yield_gap / self.mean_ds))
            k_stop = yield_k - gap_k
            if k_stop > k0:
                cap[k_stop:] = 0.0
            elif yield_k > k0 and self._yield_sweep:
                cap[k0:] = 0.0
        cap = shape_caps_backward(cap, self.ds[idxs], self.a_long)
        return np.minimum(cap, float(speed_max))
