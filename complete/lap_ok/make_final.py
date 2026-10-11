src_path = '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node_complete.py'
dst_path = '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node_final.py'
s = open(src_path).read()

reps = [
    ("        self.declare_parameter('max_speed', 0.3)\n",
     "        self.declare_parameter('max_speed', 0.5)\n"),
    ("        self.declare_parameter('smoothing_iterations', 400)\n",
     "        self.declare_parameter('smoothing_iterations', 0)\n"),
    ("        self.declare_parameter('max_steer_cmd', 0.12)\n",
     "        self.declare_parameter('max_steer_cmd', 0.42)\n"),
    ("        self.declare_parameter('yaw_rate_max', 0.18)\n",
     "        self.declare_parameter('yaw_rate_max', 0.6)\n"),
    ("        self.declare_parameter('speed_cmd_gain', 1.0)\n",
     "        self.declare_parameter('speed_cmd_gain', 1.0)\n"
     "        self.declare_parameter('recenter_rounds', 2)\n"
     "        self.declare_parameter('recenter_smooth', 0.03)\n"),
    ("        raw_pts = extract_centerline(free_mask, resolution, origin)\n",
     "        raw_pts = extract_centerline(combined_mask, resolution, origin)\n"),
    ("        race_pts = resample_closed_curve(race_pts, n_out, smooth_factor=0.01 * n_out)\n",
     "        race_pts = resample_closed_curve(race_pts, n_out, smooth_factor=0.01 * n_out)\n"
     "        for _ in range(int(self.get_parameter('recenter_rounds').value)):\n"
     "            _, rc_normals = compute_normals(race_pts)\n"
     "            rc_l, rc_r = compute_track_bounds(race_pts, rc_normals, combined_mask, resolution, origin)\n"
     "            race_pts = race_pts + rc_normals * (0.5 * (np.asarray(rc_l) - np.asarray(rc_r)))[:, None]\n"
     "            race_pts = resample_closed_curve(race_pts, n_out, smooth_factor=float(self.get_parameter('recenter_smooth').value) * n_out)\n"),
]
for old, new in reps:
    n = s.count(old)
    assert n == 1, f'pattern count {n}: {old!r}'
    s = s.replace(old, new)
open(dst_path, 'w').write(s)
print('ok', dst_path)
