import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/scripts")
import math
import cv2
import numpy as np
from race_node import load_occupancy, world_to_pixel

map_yaml = "/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml"
free_mask, occ_mask, resolution, origin = load_occupancy(map_yaml)
h, w = free_mask.shape
canvas = cv2.cvtColor((free_mask * 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
canvas[occ_mask] = (60, 60, 60)

candidates = [
    ("old default (0,1,0)", 0.0, 1.0, 0.0, (0, 255, 0)),
    ("best (-0.2,3.0,15deg)", -0.2, 3.0, 15.0, (0, 0, 255)),
    ("alt (-0.2,2.8,20deg)", -0.2, 2.8, 20.0, (255, 0, 255)),
]

for name, x, y, yaw_deg, color in candidates:
    px, py = world_to_pixel(x, y, h, resolution, origin)
    cv2.circle(canvas, (int(px), int(py)), 2, color, -1)
    yaw = math.radians(yaw_deg)
    hx, hy = x + 0.6 * math.cos(yaw), y + 0.6 * math.sin(yaw)
    hpx, hpy = world_to_pixel(hx, hy, h, resolution, origin)
    cv2.line(canvas, (int(px), int(py)), (int(hpx), int(hpy)), color, 1)
    cv2.putText(canvas, name, (int(px) + 2, int(py) - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.28, color, 1)

out = cv2.resize(canvas, (w * 3, h * 3), interpolation=cv2.INTER_NEAREST)
cv2.imwrite("/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/best_spawn_overview.png", out)

px0, py0 = world_to_pixel(-0.2, 3.0, h, resolution, origin)
crop = canvas[max(0, int(py0) - 60):int(py0) + 80, max(0, int(px0) - 80):int(px0) + 120]
out2 = cv2.resize(crop, (crop.shape[1] * 6, crop.shape[0] * 6), interpolation=cv2.INTER_NEAREST)
cv2.imwrite("/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/best_spawn_crop.png", out2)
print("wrote images")
