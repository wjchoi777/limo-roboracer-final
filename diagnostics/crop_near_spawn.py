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

for sy, color in [(-0.8, (255, 0, 255)), (3.0, (255, 0, 255))]:
    px, py = world_to_pixel(-0.2, sy, h, resolution, origin)
    cv2.circle(canvas, (int(px), int(py)), 2, color, -1)
px, py = world_to_pixel(-0.2, 1.1, h, resolution, origin)
cv2.circle(canvas, (int(px), int(py)), 2, (0, 255, 255), -1)
cv2.putText(canvas, "startline", (int(px) + 2, int(py)), cv2.FONT_HERSHEY_SIMPLEX, 0.25, (0, 255, 255), 1)

px0, py0 = world_to_pixel(0.0, 1.0, h, resolution, origin)
cv2.circle(canvas, (int(px0), int(py0)), 2, (0, 255, 0), -1)
cv2.putText(canvas, "spawn(0,1)", (int(px0) + 2, int(py0)), cv2.FONT_HERSHEY_SIMPLEX, 0.25, (0, 255, 0), 1)

crop = canvas[max(0, int(py0) - 100):int(py0) + 40, max(0, int(px0) - 60):int(px0) + 140]
out = cv2.resize(crop, (crop.shape[1] * 6, crop.shape[0] * 6), interpolation=cv2.INTER_NEAREST)
cv2.imwrite("/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics/crop_near_spawn.png", out)
print("wrote crop")
