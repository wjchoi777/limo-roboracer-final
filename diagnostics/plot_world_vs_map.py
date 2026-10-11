import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/scripts")
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics")
import cv2
import numpy as np
from race_node import load_occupancy, world_to_pixel
from world_walls import load_walls

map_yaml = "/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml"
free_mask, occ_mask, resolution, origin = load_occupancy(map_yaml)
h, w = free_mask.shape
canvas = cv2.cvtColor((free_mask * 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
canvas[occ_mask] = (60, 60, 60)

walls = load_walls()
for cx, cy, sx, sy in walls:
    x0, y0 = cx - sx / 2, cy - sy / 2
    x1, y1 = cx + sx / 2, cy + sy / 2
    px0, py0 = world_to_pixel(x0, y0, h, resolution, origin)
    px1, py1 = world_to_pixel(x1, y1, h, resolution, origin)
    cv2.rectangle(canvas, (int(px0), int(py1)), (int(px1), int(py0)), (0, 0, 255), 1)

px0, py0 = world_to_pixel(0.0, 1.0, h, resolution, origin)
cv2.circle(canvas, (int(px0), int(py0)), 2, (0, 255, 0), -1)
pxb, pyb = world_to_pixel(-0.2, 0.80, h, resolution, origin)
cv2.circle(canvas, (int(pxb), int(pyb)), 2, (255, 0, 255), -1)
import math
yaw = math.radians(20)
hx, hy = -0.2 + 0.6 * math.cos(yaw), 0.80 + 0.6 * math.sin(yaw)
hpx, hpy = world_to_pixel(hx, hy, h, resolution, origin)
cv2.line(canvas, (int(pxb), int(pyb)), (int(hpx), int(hpy)), (255, 0, 255), 1)

out = cv2.resize(canvas, (w * 3, h * 3), interpolation=cv2.INTER_NEAREST)
cv2.imwrite("/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/world_vs_map_overview.png", out)

crop = canvas[max(0, int(py0) - 140):int(py0) + 40, max(0, int(px0) - 60):int(px0) + 140]
out2 = cv2.resize(crop, (crop.shape[1] * 6, crop.shape[0] * 6), interpolation=cv2.INTER_NEAREST)
cv2.imwrite("/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/world_vs_map_crop.png", out2)
print("wrote images")
