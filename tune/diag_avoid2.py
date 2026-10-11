import sys, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node as rn
OBS=[(5.0,-0.087847578,0.3,0.8),(-3.0,3.054242265,0.3,0.8),(-8.0,1.145160234,0.3,1.0)]
npz='/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/global_path.npz'
d,c=rn.load_global_path(npz)
pts=d['path_xy']; nrm=d['path_normals']; lb=d['left_b']; rb=d['right_b']; ds=d['path_ds']
n=len(pts); mean_ds=ds.sum()/n
ramp_in=max(2,int(round(2.5/mean_ds))); ramp_out=max(2,int(round(1.5/mean_ds)))
n_ahead=int(round(3.0/mean_ds))+ramp_in; gap=max(2,int(round(0.5/mean_ds)))
for label,half,om,wm,latm in [('OLD 0.11/0.12/0.05 lat=1idx',0.11,0.12,0.05,None),
                              ('NEW 0.155/0.075/0.005 lat=0.35m',0.155,0.075,0.005,0.35)]:
    lat_pts = 1 if latm is None else max(1,int(round(latm/mean_ds)))
    print(f'== {label}  obs_need={half+om:.3f} lat_pts={lat_pts}')
    for k,(cx,cy,sx,sy) in enumerate(OBS,1):
        gx,gy=np.meshgrid(np.linspace(cx-sx/2,cx+sx/2,9),np.linspace(cy-sy/2,cy+sy/2,25))
        op=np.stack([gx.ravel(),gy.ravel()],axis=1)
        dd=np.hypot(pts[:,0]-cx,pts[:,1]-cy); j0=int(np.argmin(dd))
        start=(j0-int(2.0/mean_ds))%n
        idxs,off,info=rn.avoid_offsets(op,pts,nrm,lb,rb,start,5,n_ahead,half+om,wm,half,ramp_in,ramp_out,np.zeros(n),gap,lat_pts)
        print(f'   obs#{k} -> {[(a,b,round(o,3),f) for a,b,o,f in info]}')
