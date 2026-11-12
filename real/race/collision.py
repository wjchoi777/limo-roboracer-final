"""Exact planar solid-rectangle distances; numpy and the standard library only."""
import math
import numpy as np


def corners(x, y, yaw, length, width):
    values = (x, y, yaw, length, width)
    if not all(math.isfinite(float(v)) for v in values) or min(length, width) <= 0:
        raise ValueError('invalid rectangle pose or dimensions')
    local = np.array([[-length/2, -width/2], [length/2, -width/2],
                      [length/2, width/2], [-length/2, width/2]])
    c, s = math.cos(yaw), math.sin(yaw)
    return local @ np.array([[c, s], [-s, c]]) + (x, y)


def rectangle_distance(a, b):
    """Distance between two solid OBBs (x,y,yaw,length,width); zero on contact."""
    pa, pb = corners(*a), corners(*b)
    edges = np.vstack((pa[1] - pa[0], pa[3] - pa[0],
                       pb[1] - pb[0], pb[3] - pb[0]))
    axes = edges / np.linalg.norm(edges, axis=1)[:, None]
    aa, bb = pa @ axes.T, pb @ axes.T
    separated = (aa.max(axis=0) < bb.min(axis=0) - 1e-10) | \
                (bb.max(axis=0) < aa.min(axis=0) - 1e-10)
    if not bool(separated.any()):
        return 0.0

    def point_edges(p, q):
        start, end = q, np.roll(q, -1, axis=0)
        v = end - start
        delta = p[:, None, :] - start[None, :, :]
        t = np.clip((delta * v).sum(axis=2) / (v*v).sum(axis=1), 0., 1.)
        diff = delta - t[:, :, None] * v
        return float(np.sqrt((diff*diff).sum(axis=2).min()))
    return min(point_edges(pa, pb), point_edges(pb, pa))
