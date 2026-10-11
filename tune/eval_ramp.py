import sys, os, math, re, json
import numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/tune'); sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import monitor_trial as mt, race_node as rn
WS='/home/wj/LIMO_GAZEBO/ws_limo_humble'
W=mt.load_boxes(mt.Q1W,r'wall_\d+'); WC=W[:,:2]
d,c=rn.load_global_path(WS+'/complete/global_path.npz')
PTS=d['path_xy']; HD=d['path_heading']; NRM=d['path_normals']; LB=d['left_b']; RB=d['right_b']; DS=d['path_ds']
N=len(PTS); MDS=DS.sum()/N
CACHE={}
def obs_boxes(world):
    t=open(world).read(); out=[]
    for m in re.finditer(r'<model name="[^"]*obstacle[^"]*">(.*?)</model>', t, re.S):
        b=m.group(1)
        p=re.search(r'<pose>([^<]+)</pose>',b).group(1).split()
        s=re.search(r'<size>([^<]+)</size>',b).group(1).split()
        out.append((float(p[0]),float(p[1]),float(s[0]),float(s[1])))
    return out
def cloud(ob, step=0.04):
    cx,cy,sx,sy=ob
    gx,gy=np.meshgrid(np.arange(cx-sx/2,cx+sx/2+1e-9,step), np.arange(cy-sy/2,cy+sy/2+1e-9,step))
    return np.stack([gx.ravel(),gy.ravel()],axis=1)
def clr(i, lat, obs_all):
    key=(i,round(lat,3))
    x=PTS[i,0]+NRM[i,0]*lat; y=PTS[i,1]+NRM[i,1]*lat
    poly=mt.body_outline(x,y,HD[i])
    near=np.where(np.hypot(WC[:,0]-x,WC[:,1]-y)<2.2)[0]
    dw=min((mt.poly_box_dist(poly,W[k]) for k in near), default=9.0)
    do=9.0
    for ob in obs_all:
        if math.hypot(ob[0]-x,ob[1]-y)<2.5:
            do=min(do, mt.poly_box_dist(poly,np.array(ob)))
    return dw,do
def run(world, half, om, wm, ramp_in_m, ramp_out_m=1.5, latw=0.35):
    need=half+om
    ri=max(2,int(round(ramp_in_m/MDS))); ro=max(2,int(round(ramp_out_m/MDS)))
    na=int(round(3.0/MDS))+ri; gp=max(2,int(round(0.5/MDS))); lp=max(1,int(round(latw/MDS)))
    obs_all=obs_boxes(world)
    worst=(9,None,None)
    for ob in obs_all:
        op=cloud(ob)
        dd=np.hypot(PTS[:,0]-ob[0],PTS[:,1]-ob[1]); j0=int(np.argmin(dd))
        start=(j0-int(1.0/MDS))%N
        idxs,off,info=rn.avoid_offsets(op,PTS,NRM,LB,RB,start,5,na,need,wm,half,ri,ro,np.zeros(N),gp,lp)
        if not info: continue
        for i,o in zip(idxs,off):
            if abs(o)<0.02: continue
            dw,do=clr(int(i),float(o),obs_all)
            m=min(dw,do)
            if m<worst[0]: worst=(m,int(i),round(float(o),3))
    return worst
worlds=sorted([WS+'/worlds_q2/'+f for f in os.listdir(WS+'/worlds_q2') if f.endswith('.world')])
for ri_m in [2.5, 1.8, 1.2, 0.8]:
    print(f'===== ramp_in={ri_m} m (half 0.155, om 0.16, wm 0.05)')
    for w in worlds:
        m,i,o=run(w,0.155,0.16,0.05,ri_m)
        flag='  <== FAIL' if m<=0.0 else ''
        print(f'  {os.path.basename(w)[:30]:32s} worst_clear={m:.3f} at idx {i} off {o}{flag}')
