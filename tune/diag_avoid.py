import sys, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node as rn
OBS=[(5.0,-0.087847578,0.3,0.8),(-3.0,3.054242265,0.3,0.8),(-8.0,1.145160234,0.3,1.0)]
for npz in sys.argv[1:]:
    d,c=rn.load_global_path(npz)
    pts=d['path_xy']; nrm=d['path_normals']; lb=d['left_b']; rb=d['right_b']; ds=d['path_ds']
    n=len(pts); mean_ds=ds.sum()/n
    half=float(c['vehicle_half_width']); need=half+0.2
    ramp_in=max(2,int(round(1.5/mean_ds))); ramp_out=max(2,int(round(1.2/mean_ds)))
    n_ahead=int(round(3.0/mean_ds))+ramp_in; gap=max(2,int(round(0.5/mean_ds)))
    print(f'== {npz.split("/")[-1]} n={n} mean_ds={mean_ds:.4f} ramp_in={ramp_in} n_ahead={n_ahead} gap_pts={gap}')
    for k,(cx,cy,sx,sy) in enumerate(OBS,1):
        gx,gy=np.meshgrid(np.linspace(cx-sx/2,cx+sx/2,9),np.linspace(cy-sy/2,cy+sy/2,25))
        op=np.stack([gx.ravel(),gy.ravel()],axis=1)
        dd=np.hypot(pts[:,0]-cx,pts[:,1]-cy); j0=int(np.argmin(dd))
        start=(j0-int(2.0/mean_ds))%n
        idxs,off,info=rn.avoid_offsets(op,pts,nrm,lb,rb,start,5,n_ahead,need,0.05,half,ramp_in,ramp_out,np.zeros(n),gap)
        lat=((op-pts[j0])*nrm[j0]).sum(axis=1)
        print(f'  obs#{k} j0={j0} true lat extent=[{lat.min():+.3f},{lat.max():+.3f}] L={lb[j0]:.2f} R={rb[j0]:.2f}')
        print(f'        decision={[(a,b,round(o,3),f) for a,b,o,f in info]}  max|off|={np.abs(off).max():.3f}')
