import sys
src = sys.argv[1] if len(sys.argv) > 1 else '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node_r3.py'
dst = sys.argv[2] if len(sys.argv) > 2 else '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node.py'
s = open(src).read()

OPT = '''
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


def optimize_smooth(center, nrm, walls, margin, iters, step, buffer=0.05, rounds=40, win=9, k=60):
    nidx = near_walls(walls, center, k)
    base = local_clear(walls, nidx, center)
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

'''

reps = [
    ("\ndef exact_clear(", OPT + "\ndef exact_clear("),
    ("        self.declare_parameter('recenter_smooth', 0.03)\n",
     "        self.declare_parameter('recenter_smooth', 0.03)\n"
     "        self.declare_parameter('race_margin', 0.20)\n"
     "        self.declare_parameter('race_iters', 3000)\n"),
    ("        race_pts = np.loadtxt('/root/path_R.csv', delimiter=',')\n",
     "        race_iters = int(self.get_parameter('race_iters').value)\n"
     "        if race_iters > 0 and len(walls) > 0:\n"
     "            self.get_logger().info(f'optimizing raceline ({race_iters} iters)...')\n"
     "            _, rl_normals = compute_normals(race_pts)\n"
     "            race_pts = optimize_smooth(race_pts, rl_normals, walls, float(self.get_parameter('race_margin').value), race_iters, 0.3)\n"
     "            race_pts = resample_closed_curve(race_pts, n_out, smooth_factor=0.0)\n"),
    ("        super().__init__('race_node_complete')\n",
     "        super().__init__('race_node')\n"),
]
for old, new in reps:
    n = s.count(old)
    assert n == 1, f'pattern count {n}: {old!r}'
    s = s.replace(old, new)
assert 'path_R.csv' not in s
open(dst, 'w').write(s)
print('ok', dst)
