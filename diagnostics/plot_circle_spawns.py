import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/scripts")
import cv2
import numpy as np
from race_node import load_occupancy, world_to_pixel

map_yaml = "/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml"
free_mask, occ_mask, resolution, origin = load_occupancy(map_yaml)
h, w = free_mask.shape
canvas = cv2.cvtColor((free_mask * 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
canvas[occ_mask] = (60, 60, 60)

circles = [
    ("A r=0.333", -0.75, -0.12, 0.333, (0, 255, 0)),
    ("C r=0.775", -0.75, -0.12, 0.775, (255, 0, 0)),
    ("B r=1.587", -10.35, 4.28, 1.587, (0, 0, 255)),
]

for name, cx, cy, r, color in circles:
    pts = []
    for a in np.linspace(0, 2 * np.pi, 200):
        wx = cx + r * np.cos(a)
        wy = cy + r * np.sin(a)
        px, py = world_to_pixel(wx, wy, h, resolution, origin)
        pts.append((int(px), int(py)))
    for i in range(len(pts)):
        cv2.line(canvas, pts[i], pts[(i + 1) % len(pts)], color, 1)
    px, py = world_to_pixel(cx, cy, h, resolution, origin)
    cv2.circle(canvas, (int(px), int(py)), 2, color, -1)

out = cv2.resize(canvas, (w * 3, h * 3), interpolation=cv2.INTER_NEAREST)
cv2.imwrite("/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/circle_spawn_preview.png", out)
print("wrote preview")
