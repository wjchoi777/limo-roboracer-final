import re
import numpy as np

WORLD_FILE = "/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world"


def load_walls():
    text = open(WORLD_FILE).read()
    blocks = re.findall(
        r'<collision name="(wall_\d+)">\s*<pose>([^<]+)</pose>\s*<geometry>\s*<box>\s*<size>([^<]+)</size>',
        text,
    )
    walls = []
    for name, pose, size in blocks:
        vals = [float(v) for v in pose.split()]
        sx, sy, sz = [float(v) for v in size.split()]
        walls.append((vals[0], vals[1], sx, sy))
    return np.array(walls)


def min_clearance(walls, x, y):
    cx, cy, sx, sy = walls[:, 0], walls[:, 1], walls[:, 2], walls[:, 3]
    dx = np.maximum(np.abs(x - cx) - sx / 2.0, 0.0)
    dy = np.maximum(np.abs(y - cy) - sy / 2.0, 0.0)
    d = np.sqrt(dx ** 2 + dy ** 2)
    return float(d.min())
