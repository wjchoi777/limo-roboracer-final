import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/scripts")
import numpy as np
from race_node import load_occupancy, world_to_pixel
from scipy.ndimage import distance_transform_edt

map_yaml = "/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml"
free_mask, occ_mask, resolution, origin = load_occupancy(map_yaml)
h, w = free_mask.shape
clearance_px = distance_transform_edt(free_mask)
clearance_m = clearance_px * resolution

vehicle_half_width = 0.11
safety = 0.05
need = vehicle_half_width + safety

radii = [1.587]
n_angle = 72

ys, xs = np.nonzero(free_mask)
cand_x = np.arange(xs.min(), xs.max(), 4)
cand_y = np.arange(ys.min(), ys.max(), 4)

for r in radii:
    best = None
    best_margin = -1e9
    best_angle_margins = None
    for cxp in cand_x:
        for cyp in cand_y:
            cwx, cwy = origin[0] + cxp * resolution, origin[1] + (h - 1 - cyp) * resolution
            margins = []
            oob = False
            for a in np.linspace(0, 2 * np.pi, n_angle, endpoint=False):
                wx = cwx + r * np.cos(a)
                wy = cwy + r * np.sin(a)
                px, py = world_to_pixel(wx, wy, h, resolution, origin)
                ix, iy = int(round(px)), int(round(py))
                if not (0 <= ix < w and 0 <= iy < h):
                    oob = True
                    break
                margins.append(clearance_m[iy, ix] - need)
            if not oob:
                worst = min(margins)
                if worst > best_margin:
                    best_margin = worst
                    best = (cwx, cwy)
                    best_angle_margins = (margins, n_angle)
    print(f"radius={r:.3f} best_center={best} worst_case_margin={best_margin:.3f}")
    if best is not None:
        cx, cy = best
        spawn_x, spawn_y, spawn_yaw = cx, cy - r, 0.0
        print(f"  spawn_x={spawn_x:.3f} spawn_y={spawn_y:.3f} spawn_yaw={spawn_yaw:.3f}")
        margins, n_angle_used = best_angle_margins
        min_idx = int(np.argmin(margins))
        min_angle_deg = min_idx * 360.0 / n_angle_used
        start_angle_deg = -90.0
        delta_deg = (min_angle_deg - start_angle_deg) % 360.0
        print(f"  worst point at circle-angle={min_angle_deg:.1f} deg, "
              f"{delta_deg:.1f} deg of travel from spawn (CCW)")
