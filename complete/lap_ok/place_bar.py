import sys
import math
import subprocess
import numpy as np
sys.path.insert(0, '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node_r2 as rn

WORLD = '/home/wj/LIMO_GAZEBO/ws_limo_humble/src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world'
x0 = float(sys.argv[1])
y0 = float(sys.argv[2])
gap = float(sys.argv[3]) if len(sys.argv) > 3 else 0.45
side = sys.argv[4] if len(sys.argv) > 4 else 'left'
name = sys.argv[5] if len(sys.argv) > 5 else 'bar1'
thick = 0.15

P = np.loadtxt('/root/path_R.csv', delimiter=',')
walls = rn.load_world_walls(WORLD)
_, nrm = rn.compute_normals(P)
i = int(np.argmin(np.hypot(P[:, 0] - x0, P[:, 1] - y0)))
lb, rb = rn.exact_bounds(P[i:i + 1], nrm[i:i + 1], walls, max_d=3.0)
lb, rb = float(lb[0]), float(rb[0])
width = lb + rb
length = width - gap
if length <= 0.05:
    print(f'lane too narrow here: width {width:.2f} m')
    sys.exit(1)
p, n = P[i], nrm[i]
if side == 'left':
    c = p + n * (lb - length / 2.0)
else:
    c = p - n * (rb - length / 2.0)
yaw = math.atan2(n[1], n[0])
print(f'path idx {i} at ({p[0]:.2f},{p[1]:.2f}), lane width {width:.2f} m (left {lb:.2f}, right {rb:.2f})')
print(f'bar {length:.2f} x {thick} m attached to {side} wall, gap {gap:.2f} m, center ({c[0]:.2f},{c[1]:.2f}), yaw {math.degrees(yaw):.1f} deg')
sdf = (f'<?xml version="1.0"?><sdf version="1.6"><model name="{name}"><static>true</static><link name="link">'
       f'<collision name="c"><geometry><box><size>{length:.3f} {thick} 0.3</size></box></geometry></collision>'
       f'<visual name="v"><geometry><box><size>{length:.3f} {thick} 0.3</size></box></geometry></visual>'
       f'</link></model></sdf>')
path = f'/root/{name}.sdf'
open(path, 'w').write(sdf)
subprocess.run(['ros2', 'run', 'gazebo_ros', 'spawn_entity.py', '-entity', name, '-file', path,
                '-x', f'{c[0]:.3f}', '-y', f'{c[1]:.3f}', '-z', '0.15', '-Y', f'{yaw:.4f}'])
