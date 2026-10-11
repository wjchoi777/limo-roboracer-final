import sys, os, math, json, re
import numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node as rn

WS='/home/wj/LIMO_GAZEBO/ws_limo_humble'
Q1W=WS+'/src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world'
d,c=rn.load_global_path(WS+'/complete/global_path.npz')
PTS=d['path_xy']; NRM=d['path_normals']; LB=d['left_b']; RB=d['right_b']
WALLS=rn.load_world_walls(Q1W)

TMPL = '''    <model name="map1_obstacle_{n}">
      <static>true</static>
      <pose>{x:.6f} {y:.6f} 0.3 0 0 0</pose>
      <link name="obstacle_link">
        <collision name="obstacle_collision">
          <geometry>
            <box>
              <size>{sx} {sy} 0.6</size>
            </box>
          </geometry>
        </collision>
        <visual name="obstacle_visual">
          <geometry>
            <box>
              <size>{sx} {sy} 0.6</size>
            </box>
          </geometry>
          <material>
            <ambient>0.8 0.2 0.2 1</ambient>
            <diffuse>0.8 0.2 0.2 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
'''

def across(i, sx, sy):
    nx, ny = NRM[i]
    return 0.5*(sx*abs(nx) + sy*abs(ny))

def place(i, sx, sy, mode):
    a = across(i, sx, sy)
    if mode == 'center':
        lat = 0.0
    elif mode == 'left':
        lat = float(LB[i]) - a - 0.02
    elif mode == 'right':
        lat = -(float(RB[i]) - a - 0.02)
    elif mode.startswith('gapR'):
        lat = a - float(RB[i]) + float(mode[4:])
    elif mode.startswith('gapL'):
        lat = float(LB[i]) - a - float(mode[4:])
    else:
        lat = float(mode)
    x = PTS[i,0] + NRM[i,0]*lat
    y = PTS[i,1] + NRM[i,1]*lat
    gap_l = float(LB[i]) - (lat + a)
    gap_r = float(RB[i]) + (lat - a)
    return x, y, lat, gap_l, gap_r

def build(name, specs):
    base = open(Q1W).read()
    blocks = []
    rep = []
    for k,(i,sx,sy,mode) in enumerate(specs, 1):
        x,y,lat,gl,gr = place(i, sx, sy, mode)
        blocks.append(TMPL.format(n=k, x=x, y=y, sx=sx, sy=sy))
        rep.append(dict(n=k, idx=i, xy=[round(x,3),round(y,3)], size=[sx,sy], mode=mode,
                        lat=round(lat,3), gap_left=round(gl,3), gap_right=round(gr,3),
                        passable=bool(max(gl,gr) >= 0.36)))
    txt = '    <!-- generated robustness test obstacles -->\n' + ''.join(blocks)
    out = base.replace('  </world>', txt + '  </world>', 1)
    assert txt in out
    p = WS+'/worlds_q2/'+name+'.world'
    open(p,'w').write(out)
    print(json.dumps({'world':name, 'n_obs':len(specs), 'obstacles':rep}))
    return p

WORLDS = {
 'test_g_gap035':          [(600, 0.3, 0.8, 'gapR0.35')],
 'test_a_1obs_straight':   [(560, 0.3, 0.8, 'center')],
 'test_b_1obs_preapex':    [(378, 0.3, 0.8, 'center')],
 'test_c_2obs_str_exit':   [(220, 0.3, 0.8, 'center'), (478, 0.3, 1.0, 'center')],
 'test_d_2obs_wallhug':    [(80, 0.3, 0.8, 'left'),    (680, 0.3, 1.0, 'right')],
 'test_e_3obs_newpos':     [(120, 0.3, 0.8, 'center'), (300, 0.3, 1.0, 'center'), (600, 0.3, 0.8, 'center')],
 'test_f_3obs_mixed':      [(378, 0.3, 0.8, 'right'),  (480, 0.3, 1.0, 'center'), (660, 0.3, 0.8, 'left')],
}
import sys
sel = sys.argv[1:] if len(sys.argv)>1 else sorted(WORLDS)
for k in sel:
    build(k, WORLDS[k])
