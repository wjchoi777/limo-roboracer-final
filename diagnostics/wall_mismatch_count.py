import sys
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/scripts")
sys.path.insert(0, "/home/wj/LIMO_GAZEBO/ws_limo_humble/diagnostics")
import numpy as np
from race_node import load_occupancy, world_to_pixel
from world_walls import load_walls

map_yaml = "/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml"
free_mask, occ_mask, resolution, origin = load_occupancy(map_yaml)
h, w = free_mask.shape
walls = load_walls()

START_LINE_X = (-1.5, 1.0)
START_LINE_Y = (-1.0, 3.2)


def in_startline_zone(cx, cy):
    return START_LINE_X[0] <= cx <= START_LINE_X[1] and START_LINE_Y[0] <= cy <= START_LINE_Y[1]


def map_occupied_fraction(cx, cy, sx, sy):
    n = 7
    xs = np.linspace(cx - sx / 2, cx + sx / 2, n)
    ys = np.linspace(cy - sy / 2, cy + sy / 2, n)
    occ_count = 0
    total = 0
    unknown_count = 0
    for x in xs:
        for y in ys:
            px, py = world_to_pixel(x, y, h, resolution, origin)
            ix, iy = int(round(px)), int(round(py))
            total += 1
            if not (0 <= ix < w and 0 <= iy < h):
                unknown_count += 1
                continue
            if occ_mask[iy, ix]:
                occ_count += 1
            elif not free_mask[iy, ix]:
                unknown_count += 1
    return occ_count / total, unknown_count / total


results = []
for cx, cy, sx, sy in walls:
    occ_frac, unk_frac = map_occupied_fraction(cx, cy, sx, sy)
    results.append((cx, cy, sx, sy, occ_frac, unk_frac))

results = np.array(results, dtype=object)

in_zone = [r for r in results if in_startline_zone(r[0], r[1])]
out_zone = [r for r in results if not in_startline_zone(r[0], r[1])]

print(f"total walls: {len(results)}  in startline zone: {len(in_zone)}  rest of track: {len(out_zone)}")

outside_map_coverage = [r for r in out_zone if r[5] >= 0.5]
within_map_coverage = [r for r in out_zone if r[5] < 0.5]
print(f"\nwalls outside the startline zone whose footprint falls mostly (>=50%) "
      f"outside this map's scanned/known area entirely (other part of the facility, "
      f"not a mismatch against track the robot drives on): {len(outside_map_coverage)}")

mismatched_out = [r for r in within_map_coverage if r[4] < 0.3]
print(f"\nwalls OUTSIDE the startline zone, WITHIN the map's scanned area, with <30% "
      f"map-occupied overlap (i.e. real wall the map shows as free space -- genuine "
      f"mismatch): {len(mismatched_out)}")
for cx, cy, sx, sy, occ_frac, unk_frac in sorted(mismatched_out, key=lambda r: r[4]):
    print(f"  center=({cx:7.3f},{cy:7.3f}) size=({sx:.3f}x{sy:.3f}) map_occ_overlap={occ_frac:.2f} map_unknown_overlap={unk_frac:.2f}")

partial_out = [r for r in within_map_coverage if 0.3 <= r[4] < 0.7]
print(f"\nwalls OUTSIDE the zone with PARTIAL map overlap (0.3-0.7, edge/alignment slop): {len(partial_out)}")
for cx, cy, sx, sy, occ_frac, unk_frac in sorted(partial_out, key=lambda r: r[4]):
    print(f"  center=({cx:7.3f},{cy:7.3f}) size=({sx:.3f}x{sy:.3f}) map_occ_overlap={occ_frac:.2f}")

mismatched_in = [r for r in in_zone if r[4] < 0.3]
print(f"\n(for reference) walls INSIDE the startline zone with <30% overlap: {len(mismatched_in)}")
for cx, cy, sx, sy, occ_frac, unk_frac in sorted(mismatched_in, key=lambda r: r[4]):
    print(f"  center=({cx:7.3f},{cy:7.3f}) size=({sx:.3f}x{sy:.3f}) map_occ_overlap={occ_frac:.2f}")
