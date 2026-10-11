import sys, os, math, re, json
import numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/tune'); sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import monitor_trial as mt, race_node as rn
WS='/home/wj/LIMO_GAZEBO/ws_limo_humble'
W=mt.load_boxes(mt.Q1W,r'wall_\d+'); WC=W[:,:2]
d,c=rn.load_global_path(WS+'/complete/global_path.npz')
PTS=d['path_xy']; HD=d['path_heading']; NRM=d['path_normals']; LB=d['left_b']; RB=d['right_b']; DS=d['path_ds']
N=len(PTS); MDS=DS.sum()/N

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

def clear_at(i, lat, ob):
    x=PTS[i,0]+NRM[i,0]*lat; y=PTS[i,1]+NRM[i,1]*lat
    poly=mt.body_outline(x,y,HD[i])
    near=np.where(np.hypot(WC[:,0]-x,WC[:,1]-y)<2.0)[0]
    dw=min((mt.poly_box_dist(poly,W[k]) for k in near), default=9.0)
    do=mt.poly_box_dist(poly,np.array(ob))
    return dw,do

def run(world, half, om, wm, ramp_in_m=2.5, ramp_out_m=1.5, latw=0.35):
    need=half+om
    ri=max(2,int(round(ramp_in_m/MDS))); ro=max(2,int(round(ramp_out_m/MDS)))
    na=int(round(3.0/MDS))+ri; gp=max(2,int(round(0.5/MDS))); lp=max(1,int(round(latw/MDS)))
    rows=[]
    for k,ob in enumerate(obs_boxes(world),1):
        op=cloud(ob)
        dd=np.hypot(PTS[:,0]-ob[0],PTS[:,1]-ob[1]); j0=int(np.argmin(dd))
        start=(j0-int(1.0/MDS))%N
        idxs,off,info=rn.avoid_offsets(op,PTS,NRM,LB,RB,start,5,na,need,wm,half,ri,ro,np.zeros(N),gp,lp)
        if not info:
            rows.append(dict(obs=k, decision=None, note='not blocking'))
            continue
        ia,ib,o,feas=info[0]
        worst=(9,None)
        for ii in range(j0-6,j0+7):
            dw,do=clear_at(ii%N,o,ob)
            m=min(dw,do)
            if m<worst[0]: worst=(m,ii%N,round(dw,3),round(do,3))
        rows.append(dict(obs=k, offset=round(o,3), feasible=bool(feas),
                         min_clear=round(worst[0],3), wall=worst[2], obst=worst[3]))
    return rows

combos=[('cur 0.155/0.075/0.005',0.155,0.075,0.005),
        ('A 0.155/0.12/0.03',0.155,0.12,0.03),
        ('B 0.155/0.16/0.05',0.155,0.16,0.05),
        ('C 0.155/0.20/0.05',0.155,0.20,0.05),
        ('D 0.155/0.16/0.02',0.155,0.16,0.02)]
worlds=sorted([WS+'/worlds_q2/'+f for f in os.listdir(WS+'/worlds_q2') if f.endswith('.world')])
for name,h,om,wm in combos:
    print(f'===== {name}  obs_need={h+om:.3f}')
    for w in worlds:
        rows=run(w,h,om,wm)
        mc=[r['min_clear'] for r in rows if 'min_clear' in r]
        print(f'  {os.path.basename(w)[:28]:30s} worst={min(mc) if mc else None} ' +
              ' '.join(f"#{r['obs']}:{r.get('offset','-')}/{r.get('min_clear','-')}{'' if r.get('feasible',True) else '(F)'}" for r in rows))
