import sys, math, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/tune'); sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import monitor_trial as mt, race_node as rn
import importlib.util
spec=importlib.util.spec_from_file_location('fc','/home/wj/LIMO_GAZEBO/ws_limo_humble/tune/full_clear.py')
W=mt.load_boxes(mt.Q1W,r'wall_\d+'); WC=W[:,:2]
def footprint(x,y,yaw,n=16):
    parts=[(0.0,0.0,0.19,0.31)]
    for sx in (0.12,-0.12):
        for sy in (0.084,-0.084):
            parts.append((sx,sy,0.090,0.045))
    pts=[]
    for cx,cy,lx,ly in parts:
        for t in np.linspace(-lx/2,lx/2,n): pts += [(cx+t,cy-ly/2),(cx+t,cy+ly/2)]
        for t in np.linspace(-ly/2,ly/2,6): pts += [(cx-lx/2,cy+t),(cx+lx/2,cy+t)]
    p=np.array(pts); c,s=math.cos(yaw),math.sin(yaw)
    return np.stack([x+c*p[:,0]-s*p[:,1], y+s*p[:,0]+c*p[:,1]],axis=1)
d,c=rn.load_global_path('/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/global_path.npz')
pts=d['path_xy']; hd=d['path_heading']; k=d['path_kappa']; sp=d['path_speed']
for tx,ty in [(6.2,2.8),(-2.1,2.5),(5.72,2.56),(-9.66,4.72)]:
    j=int(np.argmin(np.hypot(pts[:,0]-tx,pts[:,1]-ty)))
    print(f'--- target ({tx},{ty}) nearest idx={j} dist={np.hypot(pts[j,0]-tx,pts[j,1]-ty):.3f}')
    for i in range(j-6,j+7):
        i%=len(pts)
        poly=footprint(pts[i,0],pts[i,1],hd[i])
        near=np.where(np.hypot(WC[:,0]-pts[i,0],WC[:,1]-pts[i,1])<1.8)[0]
        cl=min((mt.poly_box_dist(poly,W[m]) for m in near), default=9.0)
        print(f'   idx{i} xy=({pts[i,0]:6.2f},{pts[i,1]:5.2f}) k={k[i]:+6.2f} v={sp[i]:.2f} clear={cl:.3f}')
