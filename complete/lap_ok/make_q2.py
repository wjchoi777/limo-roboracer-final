import sys
src_path = sys.argv[1] if len(sys.argv) > 1 else '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node_final.py'
dst_path = sys.argv[2] if len(sys.argv) > 2 else '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node_q2.py'
s = open(src_path).read()

AVOID_FUNC = '''
def avoid_offsets(obs, path_xy, normals, left_b, right_b, start_idx, n_back, n_ahead,
                  need, wall_margin, half_width, ramp_in, ramp_out, prev_full, gap_pts):
    n = len(path_xy)
    idxs = (start_idx + np.arange(-n_back, n_ahead)) % n
    off = np.zeros(len(idxs))
    info = []
    if len(obs) == 0:
        return idxs, off, info
    win = path_xy[idxs]
    nrm = normals[idxs]
    d2 = ((obs[:, None, :] - win[None, :, :]) ** 2).sum(axis=2)
    j = np.argmin(d2, axis=1)
    dist = np.sqrt(d2[np.arange(len(obs)), j])
    lat = ((obs - win[j]) * nrm[j]).sum(axis=1)
    blk = (np.abs(lat) < need) & (dist < need + 0.1) & (j > 0) & (j < len(idxs) - 1)
    if not np.any(blk):
        return idxs, off, info
    order = np.argsort(j[blk])
    jb_all = j[blk][order]
    lat_all = lat[blk][order]
    cuts = np.where(np.diff(jb_all) > gap_pts)[0] + 1
    k = np.arange(len(idxs))
    for jj, ll in zip(np.split(jb_all, cuts), np.split(lat_all, cuts)):
        ja, jb = int(jj.min()), int(jj.max())
        seg = idxs[ja:jb + 1]
        room_l = float(left_b[seg].min()) - half_width - wall_margin
        room_r = float(right_b[seg].min()) - half_width - wall_margin
        o_l = float(ll.max()) + need
        o_r = float(ll.min()) - need
        ok_l = o_l <= room_l
        ok_r = -o_r <= room_r
        prev = float(prev_full[seg].mean())
        if ok_l and ok_r:
            if abs(prev) > 0.05:
                o = o_l if prev > 0 else o_r
            else:
                o = o_l if abs(o_l) <= abs(o_r) else o_r
        elif ok_l:
            o = o_l
        elif ok_r:
            o = o_r
        elif room_l - o_l >= room_r + o_r:
            o = min(o_l, room_l)
        else:
            o = max(o_r, -room_r)
        w = np.zeros(len(idxs))
        w[(k >= ja) & (k <= jb)] = 1.0
        m_in = (k < ja) & (k > ja - ramp_in)
        w[m_in] = 0.5 - 0.5 * np.cos(np.pi * (k[m_in] - (ja - ramp_in)) / ramp_in)
        m_out = (k > jb) & (k < jb + ramp_out)
        w[m_out] = 0.5 + 0.5 * np.cos(np.pi * (k[m_out] - jb) / ramp_out)
        v = w * o
        rep = np.abs(v) > np.abs(off)
        off[rep] = v[rep]
        info.append((int(idxs[ja]), int(idxs[jb]), o, ok_l or ok_r))
    return idxs, off, info


'''

reps = [
    ("from nav_msgs.msg import Odometry, Path\n",
     "from nav_msgs.msg import Odometry, Path\n"
     "from sensor_msgs.msg import LaserScan\n"
     "from visualization_msgs.msg import Marker\n"
     "from geometry_msgs.msg import Point\n"),
    ("\nclass RaceNodeComplete(Node):\n",
     AVOID_FUNC + "class RaceNodeComplete(Node):\n"),
    ("        self.declare_parameter('recenter_smooth', 0.03)\n",
     "        self.declare_parameter('recenter_smooth', 0.03)\n"
     "        self.declare_parameter('avoid_enable', True)\n"
     "        self.declare_parameter('obs_range', 3.0)\n"
     "        self.declare_parameter('wall_ignore', 0.15)\n"
     "        self.declare_parameter('obs_margin', 0.2)\n"
     "        self.declare_parameter('wall_margin', 0.05)\n"
     "        self.declare_parameter('avoid_speed', 0.35)\n"
     "        self.declare_parameter('ramp_in', 1.5)\n"
     "        self.declare_parameter('ramp_out', 1.2)\n"
     "        self.declare_parameter('lidar_x', 0.124)\n"
     "        self.declare_parameter('obs_memory', 3.0)\n"
     "        self.declare_parameter('obs_min_hits', 2)\n"),
    ("        self.n_path = len(race_pts)\n",
     "        self.n_path = len(race_pts)\n"
     "        _, self.path_normals = compute_normals(race_pts)\n"
     "        self.left_b, self.right_b = compute_track_bounds(race_pts, self.path_normals, combined_mask, resolution, origin)\n"
     "        self.clear_m = distance_transform_edt(combined_mask) * resolution\n"
     "        self.map_h = combined_mask.shape[0]\n"
     "        self.map_res = resolution\n"
     "        self.map_origin = origin\n"
     "        self.avoid_enable = bool(self.get_parameter('avoid_enable').value)\n"
     "        self.obs_range = float(self.get_parameter('obs_range').value)\n"
     "        self.wall_ignore = float(self.get_parameter('wall_ignore').value)\n"
     "        self.half_width = float(self.get_parameter('vehicle_half_width').value)\n"
     "        self.obs_need = self.half_width + float(self.get_parameter('obs_margin').value)\n"
     "        self.wall_margin = float(self.get_parameter('wall_margin').value)\n"
     "        self.avoid_speed = float(self.get_parameter('avoid_speed').value)\n"
     "        mean_ds = self.path_len / self.n_path\n"
     "        self.ramp_in_pts = max(2, int(round(float(self.get_parameter('ramp_in').value) / mean_ds)))\n"
     "        self.ramp_out_pts = max(2, int(round(float(self.get_parameter('ramp_out').value) / mean_ds)))\n"
     "        self.n_ahead = int(round(self.obs_range / mean_ds)) + self.ramp_in_pts\n"
     "        self.gap_pts = max(2, int(round(0.5 / mean_ds)))\n"
     "        self.lidar_x = float(self.get_parameter('lidar_x').value)\n"
     "        self.obs_memory = float(self.get_parameter('obs_memory').value)\n"
     "        self.obs_min_hits = int(self.get_parameter('obs_min_hits').value)\n"
     "        self.obs_cells = {}\n"
     "        self.offset_full = np.zeros(self.n_path)\n"
     "        self.avoiding = False\n"),
    ("        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 10)\n",
     "        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 10)\n"
     "        self.local_pub = self.create_publisher(Path, '/local_path', 10)\n"
     "        self.obs_pub = self.create_publisher(Marker, '/obstacles', 10)\n"
     "        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.on_scan, 10)\n"),
    ("    def on_odom(self, msg):\n",
     "    def on_scan(self, msg):\n"
     "        if not self.have_odom or not self.initialized:\n"
     "            return\n"
     "        now = time.time()\n"
     "        if self.avoid_enable:\n"
     "            r = np.asarray(msg.ranges, dtype=np.float64)\n"
     "            ang = msg.angle_min + np.arange(len(r)) * msg.angle_increment\n"
     "            ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, self.obs_range))\n"
     "            if np.any(ok):\n"
     "                lx = self.x + self.lidar_x * math.cos(self.yaw)\n"
     "                ly = self.y + self.lidar_x * math.sin(self.yaw)\n"
     "                a = self.yaw + ang[ok]\n"
     "                px = lx + r[ok] * np.cos(a)\n"
     "                py = ly + r[ok] * np.sin(a)\n"
     "                mx, my = world_to_pixel(px, py, self.map_h, self.map_res, self.map_origin)\n"
     "                clr = sample_field(self.clear_m, mx, my)\n"
     "                sel = clr > self.wall_ignore\n"
     "                for cx, cy in zip(np.round(px[sel] / 0.05).astype(int), np.round(py[sel] / 0.05).astype(int)):\n"
     "                    key = (int(cx), int(cy))\n"
     "                    self.obs_cells[key] = (now, self.obs_cells.get(key, (now, 0))[1] + 1)\n"
     "        self.obs_cells = {k: v for k, v in self.obs_cells.items() if now - v[0] < self.obs_memory}\n"
     "        good = [k for k, v in self.obs_cells.items() if v[1] >= self.obs_min_hits]\n"
     "        obs = np.array(good, dtype=np.float64) * 0.05 if good else np.zeros((0, 2))\n"
     "        idxs, off, info = avoid_offsets(\n"
     "            obs, self.path_xy, self.path_normals, self.left_b, self.right_b, self.nearest_idx, 5, self.n_ahead,\n"
     "            self.obs_need, self.wall_margin, self.half_width, self.ramp_in_pts, self.ramp_out_pts,\n"
     "            self.offset_full, self.gap_pts)\n"
     "        self.offset_full[:] = 0.0\n"
     "        self.offset_full[idxs] = off\n"
     "        active = bool(np.any(np.abs(off) > 0.02))\n"
     "        if active and not self.avoiding:\n"
     "            for ia, ib, o, feasible in info:\n"
     "                side = 'left' if o > 0 else 'right'\n"
     "                self.get_logger().info(f'obstacle on path idx {ia}-{ib}: pass {side}, offset {o:+.2f} m, feasible={feasible}')\n"
     "        if not active and self.avoiding:\n"
     "            self.get_logger().info('obstacle passed, back to global path')\n"
     "        self.avoiding = active\n"
     "        stamp = self.get_clock().now().to_msg()\n"
     "        lp = Path()\n"
     "        lp.header.frame_id = self.frame_id\n"
     "        lp.header.stamp = stamp\n"
     "        for i, o in zip(idxs, off):\n"
     "            ps = PoseStamped()\n"
     "            ps.header = lp.header\n"
     "            ps.pose.position.x = float(self.path_xy[i, 0] + self.path_normals[i, 0] * o)\n"
     "            ps.pose.position.y = float(self.path_xy[i, 1] + self.path_normals[i, 1] * o)\n"
     "            qx, qy, qz, qw = yaw_to_quat(float(self.path_heading[i]))\n"
     "            ps.pose.orientation.z = qz\n"
     "            ps.pose.orientation.w = qw\n"
     "            lp.poses.append(ps)\n"
     "        self.local_pub.publish(lp)\n"
     "        mk = Marker()\n"
     "        mk.header.frame_id = self.frame_id\n"
     "        mk.header.stamp = stamp\n"
     "        mk.ns = 'obstacles'\n"
     "        mk.id = 0\n"
     "        mk.type = Marker.POINTS\n"
     "        mk.action = Marker.ADD\n"
     "        mk.scale.x = 0.06\n"
     "        mk.scale.y = 0.06\n"
     "        mk.color.r = 1.0\n"
     "        mk.color.a = 1.0\n"
     "        mk.pose.orientation.w = 1.0\n"
     "        for ox, oy in obs:\n"
     "            mk.points.append(Point(x=float(ox), y=float(oy), z=0.1))\n"
     "        self.obs_pub.publish(mk)\n"
     "\n"
     "    def on_odom(self, msg):\n"),
    ("        tx = self.path_xy[tgt_idx, 0]\n"
     "        ty = self.path_xy[tgt_idx, 1]\n",
     "        tx = self.path_xy[tgt_idx, 0] + self.path_normals[tgt_idx, 0] * self.offset_full[tgt_idx]\n"
     "        ty = self.path_xy[tgt_idx, 1] + self.path_normals[tgt_idx, 1] * self.offset_full[tgt_idx]\n"),
    ("        cmd_speed = min(self.min_speed_over_arc(idx, tgt_idx), self.max_speed)\n",
     "        cmd_speed = min(self.min_speed_over_arc(idx, tgt_idx), self.max_speed)\n"
     "        if self.avoiding:\n"
     "            cmd_speed = min(cmd_speed, self.avoid_speed)\n"),
]
for old, new in reps:
    n = s.count(old)
    assert n == 1, f'pattern count {n}: {old!r}'
    s = s.replace(old, new)
open(dst_path, 'w').write(s)
print('ok', dst_path)
