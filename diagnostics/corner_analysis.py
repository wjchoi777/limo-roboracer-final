import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/scripts")
import numpy as np
from race_node import (
    load_occupancy, extract_centerline, resample_closed_curve, compute_normals,
    compute_track_bounds, optimize_raceline, path_curvature, velocity_profile,
)

map_yaml = sys.argv[1] if len(sys.argv) > 1 else "/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml"

free_mask, occ_mask, resolution, origin = load_occupancy(map_yaml)
raw_pts = extract_centerline(free_mask, resolution, origin)
center_pts = resample_closed_curve(raw_pts, 400, smooth_factor=0.02 * len(raw_pts))
tangent, normals = compute_normals(center_pts)
left_b, right_b = compute_track_bounds(center_pts, normals, free_mask, resolution, origin)
margin = 0.11 + 0.13
race_pts = optimize_raceline(center_pts, normals, left_b, right_b, margin, 300, 0.3)
race_pts = resample_closed_curve(race_pts, 400, smooth_factor=0.001 * 400)
kappa, ds, heading = path_curvature(race_pts)
speed = velocity_profile(kappa, ds, 0.35, 0.8, 0.8, 0.12, 0.15)

n = len(race_pts)
THRESH = 0.15

in_corner = np.abs(kappa) >= THRESH
corners = []
i = 0
visited = np.zeros(n, dtype=bool)
start_idx = None
for i in range(n):
    if in_corner[i] and not in_corner[i - 1]:
        start_idx = i
        break
if start_idx is None:
    print("no corners found above threshold")
    sys.exit(0)

idx = start_idx
count = 0
while count < n:
    if in_corner[idx]:
        seg = [idx]
        j = idx
        while True:
            nj = (j + 1) % n
            if in_corner[nj] and nj != start_idx:
                seg.append(nj)
                j = nj
                count += 1
            else:
                break
        corners.append(seg)
        idx = (j + 1) % n
        count += 1
    else:
        idx = (idx + 1) % n
        count += 1

print(f"{len(corners)} corners found (|kappa|>={THRESH}, min radius <= {1/THRESH:.2f} m)")
print(f"{'#':>3} {'start_pt':>18} {'minR':>6} {'arcLen':>7} {'holdT(planned v)':>17} {'avgV':>6}")
total_len = ds.sum()
print(f"total lap length: {total_len:.2f} m")
for k, seg in enumerate(corners):
    seg_kappa = [abs(kappa[i]) for i in seg]
    seg_ds = [ds[i] for i in seg]
    seg_v = [speed[i] for i in seg]
    arc_len = sum(seg_ds)
    hold_t = sum(d / v for d, v in zip(seg_ds, seg_v))
    min_r = 1.0 / max(seg_kappa)
    avg_v = arc_len / hold_t if hold_t > 0 else 0
    pt = race_pts[seg[0]]
    print(f"{k:3d} ({pt[0]:6.2f},{pt[1]:6.2f}) {min_r:6.3f} {arc_len:7.3f} {hold_t:17.2f} {avg_v:6.3f}")
