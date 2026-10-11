import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics")
import csv
from world_walls import load_walls, min_clearance

trace_csv = sys.argv[1]
vehicle_half_width = 0.11

walls = load_walls()
rows = []
with open(trace_csv) as f:
    for line in csv.reader(f):
        rows.append((float(line[0]), float(line[1]), float(line[2])))

min_clear = float('inf')
min_clear_t = None
min_clear_xy = None
collisions = []
for t, x, y in rows:
    c = min_clearance(walls, x, y)
    if c < min_clear:
        min_clear = c
        min_clear_t = t
        min_clear_xy = (x, y)
    if c < vehicle_half_width:
        collisions.append((t, x, y, c))

print(f"samples={len(rows)}")
print(f"min_clearance_m={min_clear:.4f} at t={min_clear_t} xy={min_clear_xy}")
print(f"vehicle_half_width={vehicle_half_width}")
if collisions:
    print(f"COLLISION: {len(collisions)} samples with clearance < vehicle_half_width")
    print(f"first collision at t={collisions[0][0]:.2f} xy=({collisions[0][1]:.2f},{collisions[0][2]:.2f}) clearance={collisions[0][3]:.4f}")
else:
    print("NO COLLISION: clearance stayed >= vehicle_half_width for entire trace")
