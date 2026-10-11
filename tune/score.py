import sys, os, math, json, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/tune'); sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import monitor_trial as mt, race_node as rn
WALLS = mt.load_boxes(mt.Q1W, r'wall_\d+'); WC = WALLS[:,:2]
KMAX = math.tan(0.42)/0.24
def score(npz):
    d,c = rn.load_global_path(npz)
    pts=d['path_xy']; hd=d['path_heading']; k=d['path_kappa']; ds=d['path_ds']; sp=d['path_speed']
    vals=[]
    for i in range(len(pts)):
        poly=mt.body_outline(pts[i,0],pts[i,1],hd[i])
        near=np.where(np.hypot(WC[:,0]-pts[i,0],WC[:,1]-pts[i,1])<1.8)[0]
        vals.append(min((mt.poly_box_dist(poly,WALLS[j]) for j in near), default=9.0))
    vals=np.array(vals)
    return dict(npz=os.path.basename(npz), margin=float(c['race_margin']), ms=float(c['max_speed']),
                alat=float(c['a_lat_max']), along=float(c['a_long_max']), pp=int(c['path_points']),
                rr=int(c['recenter_rounds']), rs=float(c['recenter_smooth']),
                minclr=round(float(vals.min()),4), p1=round(float(np.percentile(vals,1)),4),
                n_lt08=int((vals<0.08).sum()), n_lt10=int((vals<0.10).sum()),
                maxk=round(float(np.abs(k).max()),2), n_overk=int((np.abs(k)>KMAX).sum()),
                est=round(float((ds/np.maximum(sp,1e-3)).sum()),2), length=round(float(ds.sum()),2))
for p in sys.argv[1:]:
    print(json.dumps(score(p)))
