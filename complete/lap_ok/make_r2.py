import sys
src = sys.argv[1] if len(sys.argv) > 1 else '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node_r.py'
dst = sys.argv[2] if len(sys.argv) > 2 else '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node_r2.py'
s = open(src).read()

EXACT = '''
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

'''

reps = [
    ("\ndef avoid_offsets(", EXACT + "\ndef avoid_offsets("),
    ("        self.left_b, self.right_b = compute_track_bounds(race_pts, self.path_normals, combined_mask, resolution, origin)\n",
     "        self.left_b, self.right_b = exact_bounds(race_pts, self.path_normals, walls)\n"),
    ("        elif room_l - o_l >= room_r + o_r:\n"
     "            o = min(o_l, room_l)\n"
     "        else:\n"
     "            o = max(o_r, -room_r)\n",
     "        else:\n"
     "            wl = float(left_b[seg].min())\n"
     "            wr = float(right_b[seg].min())\n"
     "            if wl - float(ll.max()) >= wr + float(ll.min()):\n"
     "                o = 0.5 * (float(ll.max()) + wl)\n"
     "            else:\n"
     "                o = 0.5 * (float(ll.min()) - wr)\n"),
    ("        ja, jb = int(jj.min()), int(jj.max())\n",
     "        ja, jb = int(jj.min()), int(jj.max())\n"
     "        ll = lat[(j >= ja - 1) & (j <= jb + 1) & (np.abs(lat) < 2.0)]\n"),
]
for old, new in reps:
    n = s.count(old)
    assert n == 1, f'pattern count {n}: {old!r}'
    s = s.replace(old, new)
open(dst, 'w').write(s)
print('ok', dst)
