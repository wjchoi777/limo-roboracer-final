from collections import defaultdict
import math

import numpy as np

import racelib as rl


def ignore_small_occupied_islands(field, occupied, inner_point):
    labels, count = rl.label_components(~field.free)
    sizes = rl.component_sizes(labels, count)
    observed = np.bincount(labels[occupied], minlength=count + 1)
    areas = sizes * field.resolution ** 2
    candidates = (areas <= .02 + 1e-12) & (sizes == observed)
    candidates[np.r_[labels[0], labels[-1], labels[:, 0], labels[:, -1]]] = False
    col, row = rl.world_to_pixel(*inner_point, *_geometry(field))
    candidates[labels[round(row), round(col)]] = False
    candidates[0] = False
    if not candidates.any():
        return field, []

    ignored = candidates[labels]
    rows, cols = np.nonzero(ignored)
    island_ids = labels[ignored]
    total_x = np.bincount(island_ids, weights=cols, minlength=count + 1)
    total_y = np.bincount(island_ids, weights=rows, minlength=count + 1)
    report = []
    for island in np.flatnonzero(candidates):
        x, y = rl.pixel_to_world(total_x[island] / sizes[island],
                                 total_y[island] / sizes[island], *_geometry(field))
        report.append({'area_m2': float(areas[island]), 'xy_m': [float(x), float(y)]})
    return rl.WallField(field.free | ignored, field.resolution, field.origin, field.max_dist), report


def _centre_topology(field, occupied, body_area_m2):
    free = rl.fill_small_holes(field.free, field.resolution,
                               np.nextafter(body_area_m2, 0.), occupied, diagonal=False)
    if free[0].any() or free[-1].any() or free[:, 0].any() or free[:, -1].any():
        raise ValueError('the start corridor reaches the map edge')

    labels, count = rl.label_components(~free, diagonal=False)
    border = np.r_[labels[0], labels[-1], labels[:, 0], labels[:, -1]]
    holes = np.setdiff1d(np.arange(1, count + 1), border)
    sizes = rl.component_sizes(labels, count)
    holes = holes[np.argsort(sizes[holes])[::-1]]
    if not len(holes) or (len(holes) > 1 and sizes[holes[0]] < 4 * sizes[holes[1]]):
        raise ValueError('the map must show one closed track around a single inner boundary')
    inner = labels == holes[0]
    wall = np.argwhere(inner & occupied)
    if not len(wall):
        raise ValueError('the inner boundary is unobserved')
    row, col = wall[0]
    inside = rl.pixel_to_world(col, row, *_geometry(field))
    if len(holes) > 1:
        if not np.isin(holes[1:], labels[occupied]).all():
            raise ValueError('the track contains an unobserved area larger than the vehicle footprint')
        free |= np.isin(labels, holes[1:])
    return free, inner, inside


def local_obstacle_map(field, occupied, body_area_m2):
    _, _, inside = _centre_topology(field, occupied, body_area_m2)
    fixed, ignored = ignore_small_occupied_islands(field, occupied, inside)
    if not ignored:
        return field, []
    labels, count = rl.label_components(fixed.free & ~field.free)
    boxes = []
    for label in range(1, count + 1):
        rows, cols = np.nonzero(labels == label)
        xmin, xmax, ymin, ymax = cols.min(), cols.max(), rows.min(), rows.max()
        x, y = rl.pixel_to_world((xmin + xmax) / 2, (ymin + ymax) / 2, *_geometry(field))
        boxes.append((x, y, (xmax - xmin + 1) * field.resolution,
                      (ymax - ymin + 1) * field.resolution))
    return fixed, boxes


def center_loop(field, occupied, start, body_area_m2=0.322 * 0.220):
    if not field.is_free(*start[:2]):
        raise ValueError('the supplied start is outside the known free track')
    free, inner, inside = _centre_topology(field, occupied, body_area_m2)
    centre_field = (field if np.array_equal(free, field.free)
                    else rl.WallField(free, field.resolution, field.origin, field.max_dist))
    outer = ~free & ~inner
    max_clear = float(centre_field.clear[free].max())
    radius = (max(free.shape) if max_clear >= field.max_dist
              else int(math.ceil(max_clear / field.resolution)) + 2)
    signed = _distance(~outer, radius) - _distance(~inner, radius)
    signed[free] += 1e-6
    poly = _trace_zero(signed, field)

    _, ds, _ = rl.path_curvature(poly)
    points = max(40, int(float(ds.sum()) / field.resolution))
    poly = rl.resample_closed(poly, points)
    win = max(3, int(round(0.45 / field.resolution)))
    loop = rl.resample_closed(poly, points, smooth_win=win, smooth_iters=10)
    idx = int(np.argmin(np.linalg.norm(loop - start[:2], axis=1)))
    tangent, _ = rl.compute_normals(loop)
    forward = np.array([math.cos(start[2]), math.sin(start[2])])
    if np.dot(tangent[idx], forward) < 0:
        loop = loop[::-1]
        idx = len(loop) - 1 - idx
    loop = np.roll(loop, -idx, axis=0)
    turns = _winding(loop, inside)
    problem = path_problem(loop, centre_field, start, inside, turns)
    if problem:
        raise ValueError(problem)
    return loop, inside, turns


def local_offset_weights(loop, field, limits, center_margin, transition_m=1.2):
    _, _, headings = rl.path_curvature(loop)
    body_clear = rl.body_clearances(field, loop, headings,
                                    limits['body_length'], limits['body_width'])
    blocked = ((field.clearance_pts(loop) < max(center_margin, limits['path_clear_min']))
               | (body_clear < limits['body_clear_min']))
    if not blocked.any():
        return np.zeros(len(loop))

    lengths = np.linalg.norm(np.roll(loop, -1, axis=0) - loop, axis=1)
    arc = np.r_[0., np.cumsum(lengths[:-1])]
    lap = lengths.sum()
    blocked_arc = arc[blocked]
    after = np.searchsorted(blocked_arc, arc)
    before = blocked_arc[(after - 1) % len(blocked_arc)]
    after = blocked_arc[after % len(blocked_arc)]
    distance = np.minimum((arc - before) % lap, (after - arc) % lap)
    plateau_m = limits['body_length'] / 2 + field.resolution
    t = np.clip((distance - plateau_m) / transition_m, 0., 1.)
    return (1. - t) ** 3 * (1. + 3. * t + 6. * t ** 2)


def _geometry(field):
    return field.shape[0], field.resolution, field.origin


def _distance(mask, radius):
    if mask.shape[0] > mask.shape[1]:
        return rl.edt_px(mask.T, min(radius, mask.shape[0])).T
    return rl.edt_px(mask, min(radius, mask.shape[1]))


def _trace_zero(signed, field):
    side = signed > 0
    top_left = side[:-1, :-1]
    boundary = ((top_left != side[1:, :-1]) | (top_left != side[:-1, 1:])
                | (top_left != side[1:, 1:]))
    graph = defaultdict(list)
    for row, col in np.argwhere(boundary):
        edges = ((row, col, 0), (row, col + 1, 1), (row + 1, col, 0), (row, col, 1))
        crossings = [edge for edge in edges
                     if side[edge[0], edge[1]] != side[edge[0] + edge[2], edge[1] + 1 - edge[2]]]
        if len(crossings) != 2:
            raise ValueError('the middle of the mapped track contains a junction')
        a, b = crossings
        graph[a].append(b)
        graph[b].append(a)
    if not graph or any(len(neighbors) != 2 for neighbors in graph.values()):
        raise ValueError('the middle of the mapped track does not form a closed loop')
    first = next(iter(graph))
    prev, edge = None, first
    xy = []
    while not xy or edge != first:
        row, col, axis = edge
        a, b = signed[row, col], signed[row + axis, col + 1 - axis]
        frac = a / (a - b)
        xy.append(rl.pixel_to_world(col + (1 - axis) * frac, row + axis * frac,
                                    *_geometry(field)))
        u, v = graph[edge]
        prev, edge = edge, v if u == prev else u
    if len(xy) != len(graph):
        raise ValueError('the map contains more than one middle loop')
    return np.asarray(xy)


def _winding(loop, inside):
    offsets = loop - inside
    angles = np.arctan2(offsets[:, 1], offsets[:, 0])
    step = np.roll(angles, -1) - angles
    return int(round(float(np.arctan2(np.sin(step), np.cos(step)).sum()) / (2 * math.pi)))


def path_problem(loop, field, start, inside, turns):
    if not np.isfinite(loop).all():
        return 'the official route contains non-finite coordinates'
    following = np.roll(loop, -1, axis=0)
    edges = following - loop
    lengths = np.linalg.norm(edges, axis=1)
    if len(loop) < 20 or np.any(lengths < 1e-6):
        return 'the official route is degenerate'
    units = edges / lengths[:, None]
    projection = np.clip(np.sum((start[:2] - loop) * units, axis=1), 0, lengths)
    offsets = loop + projection[:, None] * units - start[:2]
    idx = int(np.argmin(np.linalg.norm(offsets, axis=1)))
    forward = np.array([math.cos(start[2]), math.sin(start[2])])
    if np.linalg.norm(offsets[idx]) > 0.50 or np.dot(units[idx], forward) < math.cos(math.pi / 4):
        return 'the official route does not pass the supplied start in its driving direction'
    if abs(turns) != 1 or _winding(loop, inside) != turns:
        return 'the official route does not circle the inner boundary once'
    if _crosses_itself(loop, following):
        return 'the official route crosses itself'
    for point, edge, length in zip(loop, edges, lengths):
        step = np.linspace(0., 1., max(2, int(math.ceil(2 * length / field.resolution)) + 1))
        if (field.clearance_pts(point + step[:, None] * edge) <= 0).any():
            return 'the official route leaves known free space'
    return None


def _crosses_itself(start, end):
    lo, hi = np.minimum(start, end), np.maximum(start, end)
    overlap = (np.maximum(lo[:, None], lo[None]) <= np.minimum(hi[:, None], hi[None])).all(axis=2)
    pairs = np.triu(overlap, k=2)
    pairs[0, -1] = False
    a, b = np.nonzero(pairs)

    def side(i, point):
        dx, dy = (end[i] - start[i]).T
        px, py = (point - start[i]).T
        return dx * py - dy * px

    return bool(((side(a, start[b]) * side(a, end[b]) <= 0)
                 & (side(b, start[a]) * side(b, end[a]) <= 0)).any())
