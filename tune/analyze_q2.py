import os, sys, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node as rn

data, cfg = rn.load_global_path('/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/global_path.npz')
pts = data['path_xy']; nrm = data['path_normals']
lb = data['left_b']; rb = data['right_b']; walls = data['walls']
half = float(cfg['vehicle_half_width'])

OBS = [(5.0,-0.087847578,0.3,0.8),(-3.0,3.054242265,0.3,0.8),(-8.0,1.145160234,0.3,1.0)]

for n,(cx,cy,sx,sy) in enumerate(OBS,1):
    d = np.hypot(pts[:,0]-cx, pts[:,1]-cy)
    j = int(np.argmin(d))
    # sample obstacle footprint
    gx,gy = np.meshgrid(np.linspace(cx-sx/2,cx+sx/2,13), np.linspace(cy-sy/2,cy+sy/2,31))
    op = np.stack([gx.ravel(),gy.ravel()],axis=1)
    # lateral offsets of obstacle points relative to path point j
    lat = ((op - pts[j]) * nrm[j]).sum(axis=1)
    lon = ((op - pts[j]) * np.array([-nrm[j,1],nrm[j,0]])).sum(axis=1)
    # track half widths at nearby path indices spanned by obstacle
    span = np.where(np.abs(((pts-pts[j])*np.array([-nrm[j,1],nrm[j,0]])).sum(axis=1))<1.0)[0]
    L = float(lb[j]); R = float(rb[j])
    gap_l = L - lat.max(); gap_r = R + lat.min()
    print(f'obs#{n} @({cx},{cy:.3f}) {sx}x{sy}  nearest path idx={j} dist={d[j]:.3f} m')
    print(f'   track bound at idx: left={L:.3f} right={R:.3f} (total {L+R:.3f} m)')
    print(f'   obstacle lateral extent: [{lat.min():+.3f}, {lat.max():+.3f}] m  long extent [{lon.min():+.3f},{lon.max():+.3f}]')
    print(f'   free gap  LEFT={gap_l:.3f} m   RIGHT={gap_r:.3f} m   (body width 0.31 -> need >=0.31)')
    for nm,g in (('left',gap_l),('right',gap_r)):
        print(f'      {nm}: fits body={g>=0.31}  with wall_margin0.05+obs_margin0.2 need={2*half+0.05+0.2:.2f}-> {g>=0.11+0.05+0.11+0.2}')
    # emulate avoid_offsets decision
    for obs_margin in (0.20,0.12,0.08,0.05):
        need = half+obs_margin
        idxs, off, info = rn.avoid_offsets(op, pts, nrm, lb, rb, j-20, 5, 200, need, 0.05, half, 30, 24, np.zeros(len(pts)), 10)
        print(f'      obs_margin={obs_margin} need={need:.2f} -> info={[(a,b,round(o,3),f) for a,b,o,f in info]}')
    print()
