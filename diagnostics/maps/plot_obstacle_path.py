import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/scripts")
import cv2
import numpy as np
from race_node import (
    load_occupancy, extract_centerline, resample_closed_curve, compute_normals,
    compute_track_bounds, optimize_raceline, path_curvature, velocity_profile,
    world_to_pixel,
)

map_yaml = "/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/maps/track_newmap_obstacle.yaml"
free_mask, occ_mask, resolution, origin = load_occupancy(map_yaml)
h, w = free_mask.shape

raw_pts = extract_centerline(free_mask, resolution, origin)
center_pts = resample_closed_curve(raw_pts, 400, smooth_factor=0.02 * len(raw_pts))
tangent, normals = compute_normals(center_pts)
left_b, right_b = compute_track_bounds(center_pts, normals, free_mask, resolution, origin)
margin = 0.11 + 0.13
race_pts = optimize_raceline(center_pts, normals, left_b, right_b, margin, 300, 0.3)
race_pts2 = resample_closed_curve(race_pts, 400, smooth_factor=0.001 * 400)

canvas = cv2.cvtColor((free_mask * 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
canvas[occ_mask] = (60, 60, 60)


def draw_poly(img, pts, color):
    for i in range(len(pts)):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % len(pts)]
        px0, py0 = world_to_pixel(x0, y0, h, resolution, origin)
        px1, py1 = world_to_pixel(x1, y1, h, resolution, origin)
        cv2.line(img, (int(px0), int(py0)), (int(px1), int(py1)), color, 1)


draw_poly(canvas, center_pts, (0, 255, 0))
draw_poly(canvas, race_pts2, (0, 0, 255))

out = cv2.resize(canvas, (w * 4, h * 4), interpolation=cv2.INTER_NEAREST)
cv2.imwrite("/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/maps/obstacle_path_overlay.png", out)
print("wrote overlay")
