import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import racelib as rl

DEFAULTS = {
    'enable': True,
    'beams': 120,
    'range_min_m': 0.15,
    'range_max_m': 8.0,
    'cap_m': 0.5,
    'trim': 0.8,
    'step_m': 0.25,
    'lat_offsets_m': [-0.25, 0.0, 0.25],
    'yaw_offsets_rad': [-0.17, 0.0, 0.17],
    'refine_lat_m': 0.12,
    'refine_yaw_rad': 0.09,
    'refine_steps': 3,
    'cost_max_m': 0.14,
    'margin_min_m': 0.05,
    'separate_m': 2.0,
}


def config(cfg):
    out = dict(DEFAULTS)
    for k, v in (cfg or {}).items():
        if k in out:
            out[k] = v
    return out


def inside_field(field, cap):
    return rl.edt_m(~field.free, field.resolution, max(2.0 * float(cap), 0.4))


def signed_boundary_distance(field, inside, x, y):
    h = field.shape[0]
    px, py = rl.world_to_pixel(np.asarray(x), np.asarray(y), h,
                               field.resolution, field.origin)
    return field.clearance(x, y) - rl.sample_field(inside, px, py)


def boundary_distance(field, inside, x, y):
    return np.abs(signed_boundary_distance(field, inside, x, y))


def match_cost(field, inside, pts, cap, trim=0.8):
    if len(pts) == 0:
        return float('inf')
    d = np.minimum(boundary_distance(field, inside, pts[:, 0], pts[:, 1]), float(cap))
    keep = max(1, int(float(trim) * len(d)))
    return float(np.mean(np.sort(d)[:keep]))


def thin_scan(ranges, angles, cfg):
    r = np.asarray(ranges, dtype=np.float64)
    a = np.asarray(angles, dtype=np.float64)
    ok = np.isfinite(r) & (r > float(cfg['range_min_m'])) & (r < float(cfg['range_max_m']))
    r, a = r[ok], a[ok]
    n = int(cfg['beams'])
    if n > 0 and len(r) > n:
        take = np.linspace(0, len(r) - 1, n).astype(int)
        r, a = r[take], a[take]
    return r, a


def points_at(pose, r, a, lidar):
    lx, ly, lyaw = lidar
    c, s = math.cos(pose[2]), math.sin(pose[2])
    mx = pose[0] + c * lx - s * ly
    my = pose[1] + s * lx + c * ly
    ang = pose[2] + lyaw + a
    return np.stack([mx + r * np.cos(ang), my + r * np.sin(ang)], axis=1)


def pose_cost(field, inside, pose, r, a, lidar, cap, trim=0.8):
    return match_cost(field, inside, points_at(pose, r, a, lidar), cap, trim)


def supported_pose_cost(field, inside, pose, ranges, angles, lidar, limit):
    pts = points_at(pose, ranges, angles, lidar)
    x, y = pts.T
    res = field.resolution
    px, py = rl.world_to_pixel(x, y, field.shape[0], res, field.origin)
    in_map = ((px >= 1) & (px < field.shape[1] - 1)
              & (py >= 1) & (py < field.shape[0] - 1))
    error = boundary_distance(field, inside, x, y)
    keep = in_map & (error <= min(0.6 * limit, 2.0 * res))
    minimum = max(36, (len(pts) + 1) // 2)
    if int(keep.sum()) < minimum:
        return None

    x, y = x[keep], y[keep]
    gx = (signed_boundary_distance(field, inside, x + res, y)
          - signed_boundary_distance(field, inside, x - res, y))
    gy = (signed_boundary_distance(field, inside, x, y + res)
          - signed_boundary_distance(field, inside, x, y - res))
    length = np.hypot(gx, gy)
    normal_ok = length > res * 0.5
    count = int(normal_ok.sum())
    if count < minimum:
        return None

    nx, ny = gx[normal_ok] / length[normal_ok], gy[normal_ok] / length[normal_ok]
    dx, dy = x[normal_ok] - pose[0], y[normal_ok] - pose[1]
    jacobian = np.column_stack((nx, ny, (dx * ny - dy * nx) / 3.0))
    spectrum = np.linalg.eigvalsh(jacobian.T @ jacobian)
    if spectrum[0] < 0.02 * spectrum.sum():
        return None
    return float(error[keep][normal_ok].mean()), count


def candidate_poses(path_xy, path_heading, cfg):
    ds = float(np.mean(np.hypot(np.diff(path_xy[:, 0]), np.diff(path_xy[:, 1]))))
    stride = max(1, int(round(float(cfg['step_m']) / max(ds, 1e-6))))
    idxs = np.arange(0, len(path_xy), stride)
    out = []
    for i in idxs:
        x, y = float(path_xy[i, 0]), float(path_xy[i, 1])
        h = float(path_heading[i])
        nx, ny = -math.sin(h), math.cos(h)
        for lat in cfg['lat_offsets_m']:
            for dy in cfg['yaw_offsets_rad']:
                out.append((int(i), x + nx * float(lat), y + ny * float(lat),
                            rl.wrap(h + float(dy))))
    return out


def refine(field, inside, pose, r, a, lidar, cfg, *, max_shift=float('inf'),
           max_turn=float('inf')):
    best = (pose_cost(field, inside, pose, r, a, lidar, cfg['cap_m'], cfg['trim']), pose)
    lat = float(cfg['refine_lat_m'])
    yaw = float(cfg['refine_yaw_rad'])
    for _ in range(int(cfg['refine_steps'])):
        improved = False
        base = best[1]
        for dx in (-lat, 0.0, lat):
            for dy in (-lat, 0.0, lat):
                for da in (-yaw, 0.0, yaw):
                    if dx == 0.0 and dy == 0.0 and da == 0.0:
                        continue
                    cand = (base[0] + dx, base[1] + dy, rl.wrap(base[2] + da))
                    if (math.hypot(cand[0] - pose[0], cand[1] - pose[1]) > max_shift
                            or abs(rl.wrap(cand[2] - pose[2])) > max_turn):
                        continue
                    c = pose_cost(field, inside, cand, r, a, lidar, cfg['cap_m'], cfg['trim'])
                    if c < best[0]:
                        best = (c, cand)
                        improved = True
        lat *= 0.5
        yaw *= 0.5
        if not improved and lat < 0.01:
            break
    return best[1], best[0]


def search(field, path_xy, path_heading, ranges, angles, lidar, cfg=None, inside=None):
    cfg = config(cfg)
    out = {'ok': False, 'why': '', 'pose': None, 'cost': float('inf'),
           'runner_cost': float('inf'), 'margin': 0.0, 'idx': -1, 'runner_idx': -1,
           'beams': 0, 'candidates': 0}
    r, a = thin_scan(ranges, angles, cfg)
    out['beams'] = int(len(r))
    if len(r) < 20:
        out['why'] = 'only %d usable beams' % len(r)
        return out
    if inside is None:
        inside = inside_field(field, cfg['cap_m'])
    cands = candidate_poses(path_xy, path_heading, cfg)
    out['candidates'] = len(cands)
    costs = np.array([pose_cost(field, inside, (x, y, h), r, a, lidar, cfg['cap_m'], cfg['trim'])
                      for _, x, y, h in cands])
    order = np.argsort(costs)
    best = order[0]
    bi = cands[best][0]
    sep = float(cfg['separate_m'])
    ds = float(np.mean(np.hypot(np.diff(path_xy[:, 0]), np.diff(path_xy[:, 1]))))
    gap = max(1, int(round(sep / max(ds, 1e-6))))
    n = len(path_xy)
    runner = None
    for k in order[1:]:
        di = abs(cands[k][0] - bi)
        if min(di, n - di) >= gap:
            runner = k
            break
    pose, cost = refine(field, inside, (cands[best][1], cands[best][2], cands[best][3]),
                        r, a, lidar, cfg)
    out['pose'] = [float(pose[0]), float(pose[1]), float(pose[2])]
    out['cost'] = float(cost)
    out['idx'] = int(bi)
    if runner is not None:
        out['runner_cost'] = float(costs[runner])
        out['runner_idx'] = int(cands[runner][0])
        out['margin'] = float(costs[runner] - cost)
    else:
        out['margin'] = float('inf')
    if cost > float(cfg['cost_max_m']):
        out['why'] = ('best match %.3f m is over the %.3f m limit'
                      % (cost, float(cfg['cost_max_m'])))
        return out
    if out['margin'] < float(cfg['margin_min_m']):
        out['why'] = ('two places on the track match almost equally (%.3f m apart in cost, '
                      'need %.3f m)' % (out['margin'], float(cfg['margin_min_m'])))
        return out
    out['ok'] = True
    out['why'] = 'matched at path index %d' % bi
    return out


def synth_scan(field, pose, lidar, n, max_range):
    lx, ly, lyaw = lidar
    c, s = math.cos(pose[2]), math.sin(pose[2])
    mx = pose[0] + c * lx - s * ly
    my = pose[1] + s * lx + c * ly
    angles = np.linspace(-math.pi, math.pi, int(n), endpoint=False)
    ranges = np.zeros(len(angles))
    for i, ang in enumerate(angles):
        d = pose[2] + lyaw + ang
        ranges[i] = rl.ray_clearance(field.free, field.resolution, field.origin,
                                     (mx, my), (math.cos(d), math.sin(d)), max_range)
    ranges[ranges <= 0.0] = float('inf')
    return ranges, angles
