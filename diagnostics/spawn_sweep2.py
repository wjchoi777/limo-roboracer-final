import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/scripts")
import math
import numpy as np
from race_node import load_occupancy, world_to_pixel
from scipy.ndimage import distance_transform_edt

map_yaml = "/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml"
free_mask, occ_mask, resolution, origin = load_occupancy(map_yaml)
h, w = free_mask.shape
clearance_m = distance_transform_edt(free_mask) * resolution

VEHICLE_HALF_WIDTH = 0.11
SAFETY = 0.05
NEED = VEHICLE_HALF_WIDTH + SAFETY
TURN_ANGLE = math.radians(90)
REF_SPEED = 0.3
N_SAMPLES = 60


def clearance_at(x, y):
    px, py = world_to_pixel(x, y, h, resolution, origin)
    ix, iy = int(round(px)), int(round(py))
    if not (0 <= ix < w and 0 <= iy < h):
        return 0.0
    return clearance_m[iy, ix]


def arc_min_clearance(sx, sy, syaw, r):
    cx = sx + r * math.sin(syaw)
    cy = sy - r * math.cos(syaw)
    start_ang = math.atan2(sy - cy, sx - cx)
    worst = float('inf')
    for i in range(N_SAMPLES + 1):
        a = start_ang - TURN_ANGLE * i / N_SAMPLES
        x = cx + r * math.cos(a)
        y = cy + r * math.sin(a)
        c = clearance_at(x, y)
        if c < worst:
            worst = c
    return worst


def best_right_turn_radius(sx, sy, syaw):
    r_candidates = np.concatenate([np.arange(0.2, 2.0, 0.02), np.arange(2.0, 6.01, 0.1)])
    best_r = None
    best_margin_at_best = None
    for r in r_candidates[::-1]:
        wc = arc_min_clearance(sx, sy, syaw, r)
        if wc >= NEED:
            best_r = r
            best_margin_at_best = wc
            break
    straight_clear = 0.0
    for i in range(N_SAMPLES + 1):
        d = 3.0 * i / N_SAMPLES
        x = sx + d * math.cos(syaw)
        y = sy + d * math.sin(syaw)
        c = clearance_at(x, y)
        if c < NEED:
            straight_clear = d
            break
    else:
        straight_clear = 3.0
    return best_r, best_margin_at_best, straight_clear


spawn_x = -0.2
spawn_ys = np.arange(-0.8, 3.01, 0.2)
spawn_yaws_deg = np.arange(-20, 21, 5)

results = []
for sy in spawn_ys:
    if clearance_at(spawn_x, sy) < NEED:
        continue
    for syaw_deg in spawn_yaws_deg:
        syaw = math.radians(syaw_deg)
        r, margin, straight_clear = best_right_turn_radius(spawn_x, sy, syaw)
        if r is None:
            continue
        hold_time = (r * TURN_ANGLE) / REF_SPEED
        results.append({
            'spawn_y': sy, 'yaw_deg': syaw_deg,
            'min_radius': r, 'margin': margin,
            'straight_runway': straight_clear,
            'hold_time': hold_time,
        })

results.sort(key=lambda r: (r['min_radius'], -r['straight_runway']))

print(f"{len(results)} valid candidates (smaller min_radius = tighter forced turn = worse)")
print(f"{'spawn_y':>8} {'yaw_deg':>8} {'minR':>6} {'margin':>7} {'runway':>7} {'holdT':>7}")
for r in results[:10]:
    print(f"{r['spawn_y']:8.2f} {r['yaw_deg']:8.0f} {r['min_radius']:6.3f} {r['margin']:7.3f} "
          f"{r['straight_runway']:7.3f} {r['hold_time']:7.2f}")

results.sort(key=lambda r: (-r['min_radius'], -r['straight_runway']))
print("\n--- best (largest min_radius = gentlest, safest) ---")
for r in results[:10]:
    print(f"{r['spawn_y']:8.2f} {r['yaw_deg']:8.0f} {r['min_radius']:6.3f} {r['margin']:7.3f} "
          f"{r['straight_runway']:7.3f} {r['hold_time']:7.2f}")
