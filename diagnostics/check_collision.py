import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/scripts")
import csv
import numpy as np
from race_node import load_occupancy, world_to_pixel
from scipy.ndimage import distance_transform_edt

map_yaml = sys.argv[1]
trace_csv = sys.argv[2]
vehicle_half_width = 0.11

free_mask, occ_mask, resolution, origin = load_occupancy(map_yaml)
h, w = free_mask.shape
clearance_px = distance_transform_edt(free_mask)

rows = []
with open(trace_csv) as f:
    for line in csv.reader(f):
        rows.append((float(line[0]), float(line[1]), float(line[2])))

min_clear = float('inf')
min_clear_t = None
min_clear_xy = None
collisions = []
for t, x, y in rows:
    px, py = world_to_pixel(x, y, h, resolution, origin)
    ix, iy = int(round(px)), int(round(py))
    if 0 <= ix < w and 0 <= iy < h:
        clear_m = clearance_px[iy, ix] * resolution
    else:
        clear_m = 0.0
    if clear_m < min_clear:
        min_clear = clear_m
        min_clear_t = t
        min_clear_xy = (x, y)
    if clear_m < vehicle_half_width:
        collisions.append((t, x, y, clear_m))

print(f"samples={len(rows)}")
print(f"min_clearance_m={min_clear:.4f} at t={min_clear_t} xy={min_clear_xy}")
print(f"vehicle_half_width={vehicle_half_width}")
if collisions:
    print(f"COLLISION: {len(collisions)} samples with clearance < vehicle_half_width")
    print(f"first collision at t={collisions[0][0]:.2f} xy=({collisions[0][1]:.2f},{collisions[0][2]:.2f}) clearance={collisions[0][3]:.4f}")
else:
    print("NO COLLISION: clearance stayed >= vehicle_half_width for entire trace")
