import argparse
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy import ndimage

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import racelib as rl
import relocalize as rz


def primitive(parent, name, shape, values, pose):
    for tag in ('collision', 'visual'):
        part = ET.SubElement(parent, tag, name=f'{name}_{tag}')
        ET.SubElement(part, 'pose').text = ' '.join(map(str, pose))
        geometry = ET.SubElement(ET.SubElement(part, 'geometry'), shape)
        for key, value in values.items():
            ET.SubElement(geometry, key).text = str(value)


def static_link(world, name):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    return ET.SubElement(model, 'link', name='body')


def make_world(field, occluders, radius):
    root = ET.Element('sdf', version='1.6')
    world = ET.SubElement(root, 'world', name='wall_occlusion')
    physics = ET.SubElement(world, 'physics', name='ode', type='ode')
    ET.SubElement(physics, 'max_step_size').text = '0.004'
    ET.SubElement(physics, 'real_time_update_rate').text = '250'
    floor = static_link(world, 'floor')
    primitive(floor, 'floor', 'box', {'size': '100 100 0.1'}, (0, 0, -0.05, 0, 0, 0))
    walls = static_link(world, 'map_walls')
    boundary = ~field.free & ndimage.binary_dilation(field.free)
    for row, line in enumerate(boundary):
        edges = np.flatnonzero(np.diff(np.r_[False, line, False]))
        for lo, end in zip(edges[::2], edges[1::2]):
            x, y = rl.pixel_to_world((lo + end - 1) / 2, row, field.shape[0],
                                     field.resolution, field.origin)
            size = f'{(end-lo)*field.resolution:.7f} {field.resolution} 0.55'
            primitive(walls, f'wall_{row}_{lo}', 'box', {'size': size}, (x, y, .275, 0, 0, 0))
    for idx, (x, y) in enumerate(occluders):
        crowd = static_link(world, f'crowd_{idx}')
        primitive(crowd, 'person', 'cylinder', {'radius': radius, 'length': 1.65},
                  (x, y, .825, 0, 0, 0))
    return root


def place_crowd(field, path, pose, count, radius):
    x, y, heading = pose
    lidar_x = .124
    sensor = np.array([x + lidar_x * math.cos(heading), y + lidar_x * math.sin(heading)])
    azimuth = np.deg2rad(np.linspace(-110, 110, 249)) + heading
    dirs = np.column_stack((np.cos(azimuth), np.sin(azimuth)))
    ranges = np.array([rl.ray_clearance(field.free, field.resolution, field.origin,
                                        sensor, ray, 8.) for ray in dirs])
    hits = sensor + np.minimum(ranges + field.resolution, 8.)[:, None] * dirs
    px, py = rl.world_to_pixel(hits[:, 0], hits[:, 1], field.shape[0], field.resolution, field.origin)
    px = np.clip(np.rint(px).astype(int), 0, field.shape[1] - 1)
    py = np.clip(np.rint(py).astype(int), 0, field.shape[0] - 1)
    blocked_y, blocked_x = ndimage.distance_transform_edt(
        field.free, return_distances=False, return_indices=True)[:, py, px]
    enclosed = ndimage.binary_fill_holes(field.free) & ~field.free
    outer = ~enclosed[blocked_y, blocked_x] & (ranges > .65) & (ranges < 8.)
    inner = enclosed[blocked_y, blocked_x] & (ranges < 8.)
    candidates = []
    for i in np.flatnonzero(outer)[::2]:
        for ratio in (.48, .60, .72, .82):
            center = sensor + dirs[i] * (ranges[i] * ratio)
            if field.clearance_at(*center) < radius + .04 or np.linalg.norm(center - sensor) < .60:
                continue
            if np.min(np.linalg.norm(path['path_xy'] - center, axis=1)) < radius + .18:
                continue
            relative = center - sensor
            along = dirs @ relative
            perpendicular2 = relative @ relative - along * along
            front = along - np.sqrt(np.maximum(0., radius**2 - perpendicular2))
            covers = (perpendicular2 <= radius**2) & (front > .12) & (front < ranges)
            if np.sum(covers & inner) <= 2 and np.any(covers & outer):
                candidates.append((center, covers, front))
    selected = []
    covered = np.zeros(len(dirs), dtype=bool)
    altered = ranges.copy()
    for _ in range(count):
        best, gain = None, 0
        for center, covers, front in candidates:
            if any(np.linalg.norm(center - other) < 2 * radius for other in selected):
                continue
            extra = int(np.sum(covers & outer & ~covered))
            if extra > gain:
                best, gain = (center, covers, front), extra
        if best is None:
            break
        center, covers, front = best
        selected.append(center)
        covered |= covers
        altered[covers] = np.minimum(altered[covers], front[covers])
    cases = (ranges, altered)
    inside = rz.inside_field(field, .5)
    errors = [rz.pose_cost(field, inside, pose, arr, azimuth - heading, (lidar_x, 0., 0.), .5)
              for arr in cases]
    return selected, dict(original_outer_beams=int(outer.sum()), affected_outer_beams=int((outer & covered).sum()),
                          affected_inner_beams=int((inner & covered).sum()), predicted_match_error_m=errors)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map_yaml', type=Path)
    ap.add_argument('path_npz', type=Path)
    ap.add_argument('output_dir', type=Path)
    ap.add_argument('--path-index', type=int, default=120)
    ap.add_argument('--people', type=int, default=10)
    args = ap.parse_args()
    path, _ = rl.load_global_path(str(args.path_npz))
    free, occ, res, origin, _ = rl.load_map(str(args.map_yaml))
    drivable = rl.drivable_mask(free, occ, res, origin, path['path_xy'][0], hole_fill_max_m2=0.)
    field = rl.WallField(drivable, res, origin, max_dist=4.)
    i = args.path_index
    pose = tuple(map(float, (*path['path_xy'][i], path['path_heading'][i])))
    radius = .27
    people, detail = place_crowd(field, path, pose, args.people, radius)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    for name, props in (('clear', []), ('crowd', people)):
        tree = ET.ElementTree(make_world(field, props, radius))
        ET.indent(tree)
        tree.write(args.output_dir / f'{name}.world', encoding='unicode')
    result = dict(path_index=i, spawn=pose, people=[p.tolist() for p in people], **detail)
    (args.output_dir / 'scenario.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
