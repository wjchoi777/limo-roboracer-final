import sys
src = sys.argv[1] if len(sys.argv) > 1 else '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node_r2.py'
dst = sys.argv[2] if len(sys.argv) > 2 else '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node_r3.py'
s = open(src).read()

FUNC = '''
def exact_clear(walls, pts):
    if len(walls) == 0 or len(pts) == 0:
        return np.full(len(pts), 1e9)
    dx = np.maximum(np.abs(pts[:, 0:1] - walls[None, :, 0]) - walls[None, :, 2] / 2.0, 0.0)
    dy = np.maximum(np.abs(pts[:, 1:2] - walls[None, :, 1]) - walls[None, :, 3] / 2.0, 0.0)
    return np.sqrt(dx ** 2 + dy ** 2).min(axis=1)

'''

reps = [
    ("\ndef exact_bounds(", FUNC + "\ndef exact_bounds("),
    ("                mx, my = world_to_pixel(px, py, self.map_h, self.map_res, self.map_origin)\n"
     "                clr = sample_field(self.clear_m, mx, my)\n",
     "                clr = exact_clear(self.walls, np.stack([px, py], axis=1))\n"),
    ("        self.left_b, self.right_b = exact_bounds(race_pts, self.path_normals, walls)\n",
     "        self.left_b, self.right_b = exact_bounds(race_pts, self.path_normals, walls)\n"
     "        self.walls = walls\n"
     "        self.last_obs_log = 0.0\n"),
    ("        obs = np.array(good, dtype=np.float64) * 0.05 if good else np.zeros((0, 2))\n",
     "        obs = np.array(good, dtype=np.float64) * 0.05 if good else np.zeros((0, 2))\n"
     "        if len(obs) and now - self.last_obs_log > 2.0:\n"
     "            self.last_obs_log = now\n"
     "            dd = np.hypot(obs[:, 0] - self.x, obs[:, 1] - self.y)\n"
     "            self.get_logger().info(f'obstacle cells {len(obs)}, nearest {dd.min():.2f} m')\n"),
]
for old, new in reps:
    n = s.count(old)
    assert n == 1, f'pattern count {n}: {old!r}'
    s = s.replace(old, new)
open(dst, 'w').write(s)
print('ok', dst)
