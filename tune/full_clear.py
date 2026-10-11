import sys, math, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/tune'); sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import monitor_trial as mt, race_node as rn
W = mt.load_boxes(mt.Q1W, r'wall_\d+'); WC = W[:,:2]
def footprint(x,y,yaw,n=16):
    parts=[(0.0,0.0,0.19,0.31)]
    for sx in (0.12,-0.12):
        for sy in (0.084,-0.084):
            parts.append((sx,sy,0.090,0.045))
    pts=[]
    for cx,cy,lx,ly in parts:
        for t in np.linspace(-lx/2,lx/2,n):
            pts += [(cx+t,cy-ly/2),(cx+t,cy+ly/2)]
        for t in np.linspace(-ly/2,ly/2,max(4,int(n*ly/lx))):
            pts += [(cx-lx/2,cy+t),(cx+lx/2,cy+t)]
    p=np.array(pts); c,s=math.cos(yaw),math.sin(yaw)
    return np.stack([x+c*p[:,0]-s*p[:,1], y+s*p[:,0]+c*p[:,1]],axis=1)
d,c=rn.load_global_path(sys.argv[1])
pts=d['path_xy']; hd=d['path_heading']
vals=[]
for i in range(len(pts)):
    poly=footprint(pts[i,0],pts[i,1],hd[i])
    near=np.where(np.hypot(WC[:,0]-pts[i,0],WC[:,1]-pts[i,1])<1.8)[0]
    vals.append(min((mt.poly_box_dist(poly,W[j]) for j in near), default=9.0))
v=np.array(vals)
o=np.argsort(v)[:10]
print(f'FULL footprint (body+wheels) clearance along path: min={v.min():.4f}, 1%={np.percentile(v,1):.4f}')
print('10 tightest:', [(int(i), round(float(v[i]),4), round(float(pts[i,0]),2), round(float(pts[i,1]),2)) for i in o])
# the stall location
j=int(np.argmin(np.hypot(pts[:,0]-7.754,pts[:,1]-3.08)))
print(f'near stall point idx={j} xy=({pts[j,0]:.2f},{pts[j,1]:.2f}) full_clear={v[j]:.4f}')
for k in range(j-4,j+5):
    print(f'   idx{k%len(pts)} xy=({pts[k,0]:.2f},{pts[k,1]:.2f}) full={v[k]:.4f}')
