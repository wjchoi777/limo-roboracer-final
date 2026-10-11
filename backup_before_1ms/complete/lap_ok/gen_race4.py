import sys
import numpy as np
import cv2
sys.path.insert(0, '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node_final as rn

MAP = '/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml'
WORLD = '/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world'
N = 400


def near_walls(walls, center, k):
    d = np.hypot(center[:, 0:1] - walls[None, :, 0], center[:, 1:2] - walls[None, :, 1])
    return np.argsort(d, axis=1)[:, :min(k, len(walls))]


def local_clear(walls, nidx, pts):
    w = walls[nidx]
    dx = np.maximum(np.abs(pts[:, 0:1] - w[:, :, 0]) - w[:, :, 2] / 2.0, 0.0)
    dy = np.maximum(np.abs(pts[:, 1:2] - w[:, :, 1]) - w[:, :, 3] / 2.0, 0.0)
    return np.sqrt(dx ** 2 + dy ** 2).min(axis=1)


def project(center, nrm, walls, nidx, off, need):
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


def optimize_smooth(center, nrm, walls, margin, iters, step, buffer=0.05, rounds=40, win=9, k=60):
    nidx = near_walls(walls, center, k)
    base = local_clear(walls, nidx, center)
    need = np.minimum(margin, base)
    need_b = np.minimum(margin + buffer, base)
    off = np.zeros(len(center))
    for _ in range(iters):
        cur = center + nrm * off[:, None]
        lap = 0.5 * (np.roll(cur, 1, axis=0) + np.roll(cur, -1, axis=0)) - cur
        off = project(center, nrm, walls, nidx, off + step * np.einsum('ij,ij->i', lap, nrm), need_b)
    for _ in range(rounds):
        off = project(center, nrm, walls, nidx, smooth_circ(off, win), need_b)
    off = smooth_circ(off, win)
    off = project(center, nrm, walls, nidx, off, need)
    return center + nrm * off[:, None]


def all_clear(walls, pts):
    dx = np.maximum(np.abs(pts[:, 0:1] - walls[None, :, 0]) - walls[None, :, 2] / 2.0, 0.0)
    dy = np.maximum(np.abs(pts[:, 1:2] - walls[None, :, 1]) - walls[None, :, 3] / 2.0, 0.0)
    return np.sqrt(dx ** 2 + dy ** 2).min(axis=1)


free_mask, occ_mask, res, origin = rn.load_occupancy(MAP)
walls = rn.load_world_walls(WORLD)
comb = rn.rasterize_walls(free_mask, res, origin, walls)
H, W = comb.shape[:2]
ox, oy = origin

raw = rn.extract_centerline(comb, res, origin)
raw = rn.project_clear(raw, comb, res, origin)
gaps = np.linalg.norm(np.diff(raw, axis=0, append=raw[0:1]), axis=1)
raw = raw[gaps > 1e-4]
c = rn.resample_closed_curve(raw, N, smooth_factor=0.02 * len(raw))
c = rn.resample_closed_curve(c, N, smooth_factor=0.01 * N)
for _ in range(2):
    _, nr = rn.compute_normals(c)
    l, r = rn.compute_track_bounds(c, nr, comb, res, origin)
    c = c + nr * (0.5 * (np.asarray(l) - np.asarray(r)))[:, None]
    c = rn.resample_closed_curve(c, N, smooth_factor=0.03 * N)
center = c
_, nrm = rn.compute_normals(center)


def metrics(p):
    kappa, ds, heading = rn.path_curvature(p)
    clr = all_clear(walls, p)
    return ds.sum(), float(clr.min()), int((clr < 0.25).sum()), float(np.abs(kappa).max())


L0, c0, n0, k0 = metrics(center)
print(f'CENTER: length {L0:.2f} m (lap ~{L0/0.5:.1f} s), min wall clr {c0:.3f}, pts<0.25m {n0}, max|kappa| {k0:.2f}')
best = None
for margin in (0.20, 0.25, 0.30):
    for iters in (1000, 3000):
        q = optimize_smooth(center, nrm, walls, margin, iters, 0.3)
        p = rn.resample_closed_curve(q, N, smooth_factor=0.0)
        L, cw, nlow, k = metrics(p)
        ok = cw >= min(margin, c0) - 0.02 and k <= 1.8
        print(f'margin {margin:.2f} iters {iters:4d}: length {L:.2f} m (lap ~{L/0.5:.1f} s), min wall clr {cw:.3f}, pts<0.25m {nlow}, max|kappa| {k:.2f} {"OK" if ok else "--"}', flush=True)
        if ok and (best is None or L < best[0]):
            best = (L, margin, iters, p)

if best is None:
    print('no candidate passed')
else:
    L, margin, iters, P = best
    print(f'CHOSEN margin {margin:.2f} iters {iters}: length {L:.2f} m, lap ~{L/0.5:.1f} s')
    np.savetxt('/root/path_R.csv', P, delimiter=',', fmt='%.4f')
    S = 4
    img = np.zeros((H, W, 3), np.uint8)
    img[free_mask.astype(bool)] = (255, 255, 255)
    img[free_mask.astype(bool) & ~comb.astype(bool)] = (0, 0, 200)
    img = cv2.resize(img, (W * S, H * S), interpolation=cv2.INTER_NEAREST)

    def px(x, y):
        return int((x - ox) / res * S), int((H - 1 - (y - oy) / res) * S)
    cv2.polylines(img, [np.array([px(x, y) for x, y in center], np.int32)], True, (0, 160, 0), 2)
    cv2.polylines(img, [np.array([px(x, y) for x, y in P], np.int32)], True, (255, 0, 0), 2)
    cv2.imwrite('/root/path_R.png', img)
    print('saved /root/path_R.csv, /root/path_R.png')
