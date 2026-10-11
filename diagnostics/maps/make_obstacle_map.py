import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/scripts")
import shutil
import cv2
import numpy as np
from race_node import (
    load_occupancy, extract_centerline, resample_closed_curve, compute_normals,
    compute_track_bounds, world_to_pixel,
)

src_yaml = "/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml"
src_pgm = "/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.pgm"
out_pgm = "/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/maps/track_newmap_obstacle.pgm"
out_yaml = "/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/maps/track_newmap_obstacle.yaml"

free_mask, occ_mask, resolution, origin = load_occupancy(src_yaml)
h, w = free_mask.shape

raw_pts = extract_centerline(free_mask, resolution, origin)
center_pts = resample_closed_curve(raw_pts, 400, smooth_factor=0.02 * len(raw_pts))
tangent, normals = compute_normals(center_pts)
left_b, right_b = compute_track_bounds(center_pts, normals, free_mask, resolution, origin)

safe_idx = np.arange(60, 260)
total_w = left_b[safe_idx] + right_b[safe_idx]
best = safe_idx[np.argmax(total_w)]
print("obstacle center index", best, "point", center_pts[best], "left", left_b[best], "right", right_b[best])

cx, cy = center_pts[best]
nx, ny = normals[best]
obs_half_len = 0.35
obs_width = 0.35
offset = right_b[best] * 0.35
ox = cx - nx * offset
oy = cy - ny * offset
tx, ty = tangent[best]

img = cv2.imread(src_pgm, cv2.IMREAD_GRAYSCALE)
out_img = img.copy()

n_steps = 40
for s in np.linspace(-obs_half_len, obs_half_len, n_steps):
    for wd in np.linspace(-obs_width / 2, obs_width / 2, n_steps):
        wx = ox + tx * s + nx * wd
        wy = oy + ty * s + ny * wd
        px, py = world_to_pixel(wx, wy, h, resolution, origin)
        ix, iy = int(round(px)), int(round(py))
        if 0 <= ix < w and 0 <= iy < h:
            out_img[iy, ix] = 0

cv2.imwrite(out_pgm, out_img)
with open(src_yaml) as f:
    yaml_text = f.read()
yaml_text = yaml_text.replace("track_newmap.pgm", "track_newmap_obstacle.pgm")
with open(out_yaml, "w") as f:
    f.write(yaml_text)

print("obstacle world pos", ox, oy)
print("wrote", out_pgm, out_yaml)

canvas = cv2.cvtColor(out_img, cv2.COLOR_GRAY2BGR)
canvas = cv2.resize(canvas, (w * 3, h * 3), interpolation=cv2.INTER_NEAREST)
cv2.imwrite("/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/maps/obstacle_preview.png", canvas)
