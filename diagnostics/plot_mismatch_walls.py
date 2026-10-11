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
    cv2.rectangle(canvas, (int(px0), int(py1)), (int(px1), int(py0)), (0, 140, 255), -1)

out = cv2.resize(canvas, (w * 3, h * 3), interpolation=cv2.INTER_NEAREST)
cv2.imwrite("/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/all_walls_filled.png", out)
print("wrote")
