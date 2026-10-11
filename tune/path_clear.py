import sys, os, math, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/tune')
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import monitor_trial as mt
import race_node as rn
npz = sys.argv[1] if len(sys.argv)>1 else '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/global_path.npz'
data,cfg = rn.load_global_path(npz)
pts=data['path_xy']; hd=data['path_heading']; walls=mt.load_boxes(mt.Q1W, r'wall_\d+')
wc=walls[:,:2]
best=1e9; arg=None; vals=[]
for i in range(len(pts)):
    x,y=pts[i]; yaw=hd[i]
    poly=mt.body_outline(x,y,yaw)
    near=np.where(np.hypot(wc[:,0]-x,wc[:,1]-y)<1.8)[0]
    d=min((mt.poly_box_dist(poly,walls[k]) for k in near), default=9.0)
    vals.append(d)
    if d<best: best=d; arg=(i,round(x,3),round(y,3))
vals=np.array(vals)
print(f'npz={os.path.basename(npz)} race_margin={cfg["race_margin"]} max_speed={cfg["max_speed"]}')
print(f'body-to-wall clearance along path: min={best:.4f} at idx {arg}, 1%={np.percentile(vals,1):.4f}, median={np.median(vals):.3f}')
print(f'idxs with clearance<0.05: {(vals<0.05).sum()},  <0.08: {(vals<0.08).sum()}, <0.10: {(vals<0.10).sum()}')
