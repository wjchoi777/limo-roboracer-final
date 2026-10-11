import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/scripts")
import math
import numpy as np
from race_node import (
    load_occupancy, extract_centerline, resample_closed_curve, compute_normals,
    compute_track_bounds, path_curvature, world_to_pixel,
)

map_yaml = "/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml"
free_mask, occ_mask, resolution, origin = load_occupancy(map_yaml)
h, w = free_mask.shape

raw_pts = extract_centerline(free_mask, resolution, origin)
center_pts = resample_closed_curve(raw_pts, 800, smooth_factor=0.02 * len(raw_pts))
tangent, normals = compute_normals(center_pts)
left_b, right_b = compute_track_bounds(center_pts, normals, free_mask, resolution, origin)
kappa, ds, heading = path_curvature(center_pts)
n = len(center_pts)

REF_SPEED = 0.3
CORNER_KAPPA_THRESH = 0.15
MAX_WALK_M = 8.0

spawn_x = -0.2
spawn_ys = np.arange(-0.8, 3.01, 0.2)
spawn_yaws_deg = np.arange(-20, 21, 5)

results = []
for sy in spawn_ys:
    px, py = world_to_pixel(spawn_x, sy, h, resolution, origin)
    ix, iy = int(round(px)), int(round(py))
    if not (0 <= ix < w and 0 <= iy < h) or not free_mask[iy, ix]:
        continue
    d = np.hypot(center_pts[:, 0] - spawn_x, center_pts[:, 1] - sy)
    i0 = int(np.argmin(d))
    dist_to_centerline = d[i0]

    for syaw_deg in spawn_yaws_deg:
        syaw = math.radians(syaw_deg)
        hvec = np.array([math.cos(syaw), math.sin(syaw)])
        fwd_align = np.dot(tangent[i0], hvec)
        bwd_align = np.dot(-tangent[i0], hvec)
        step = 1 if fwd_align >= bwd_align else -1

        track_heading = heading[i0] if step == 1 else (heading[i0] + math.pi)
        heading_error = math.degrees(abs(math.atan2(math.sin(syaw - track_heading), math.cos(syaw - track_heading))))

        idx = i0
        walked = 0.0
        seg_kappa = []
        seg_left = []
        seg_right = []
        seg_ds = []
        started = False
        corner_started_at = None
        while walked < MAX_WALK_M:
            k = abs(kappa[idx])
            if k >= CORNER_KAPPA_THRESH:
                if not started:
                    started = True
                    corner_started_at = walked
                seg_kappa.append(k)
                seg_left.append(left_b[idx])
                seg_right.append(right_b[idx])
                seg_ds.append(ds[idx])
            elif started:
                break
            walked += ds[idx]
            idx = (idx + step) % n

        if not seg_kappa:
            continue

        min_radius = 1.0 / max(seg_kappa)
        min_wall = min(min(seg_left), min(seg_right))
        corner_len = sum(seg_ds)
        hold_time = corner_len / REF_SPEED
        entry_gap_time = corner_started_at / REF_SPEED

        results.append({
            'spawn_y': sy, 'spawn_yaw_deg': syaw_deg,
            'dist_to_centerline': dist_to_centerline,
            'heading_error': heading_error,
            'min_radius': min_radius, 'min_wall': min_wall,
            'corner_len': corner_len, 'hold_time': hold_time,
            'entry_gap_time': entry_gap_time,
        })

results.sort(key=lambda r: (-r['min_radius'], -r['min_wall'], r['heading_error'], r['hold_time']))

print(f"{len(results)} valid spawn candidates")
print(f"{'spawn_y':>8} {'yaw_deg':>8} {'d2cl':>6} {'hdgErr':>7} {'minR':>6} {'minWall':>8} {'cornerLen':>10} {'holdT':>7} {'entryGap':>9}")
for r in results[:15]:
    print(f"{r['spawn_y']:8.2f} {r['spawn_yaw_deg']:8.0f} {r['dist_to_centerline']:6.3f} {r['heading_error']:7.2f} "
          f"{r['min_radius']:6.3f} {r['min_wall']:8.3f} {r['corner_len']:10.3f} "
          f"{r['hold_time']:7.2f} {r['entry_gap_time']:9.2f}")

print("\n--- worst 5 (for contrast) ---")
for r in results[-5:]:
    print(f"{r['spawn_y']:8.2f} {r['spawn_yaw_deg']:8.0f} {r['dist_to_centerline']:6.3f} {r['heading_error']:7.2f} "
          f"{r['min_radius']:6.3f} {r['min_wall']:8.3f} {r['corner_len']:10.3f} "
          f"{r['hold_time']:7.2f} {r['entry_gap_time']:9.2f}")
