import sys, os, math, re, json
import numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/tune'); sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import monitor_trial as mt, race_node as rn
WS='/home/wj/LIMO_GAZEBO/ws_limo_humble'
W=mt.load_boxes(mt.Q1W,r'wall_\d+'); WC=W[:,:2]
d,c=rn.load_global_path(WS+'/complete/global_path.npz')
PTS=d['path_xy']; HD=d['path_heading']; NRM=d['path_normals']

def obs_boxes(world):
    t=open(world).read()
    out=[]
    for m in re.finditer(r'<model name="[^"]*obstacle[^"]*">(.*?)</model>', t, re.S):
        b=m.group(1)
        pose=re.search(r'<pose>([^<]+)</pose>', b).group(1).split()
        size=re.search(r'<size>([^<]+)</size>', b).group(1).split()
        out.append((float(pose[0]),float(pose[1]),float(size[0]),float(size[1])))
    return out

def best_offset(i, ob):
    res=(-9,None)
    for lat in np.arange(-1.3,1.31,0.01):
        x=PTS[i,0]+NRM[i,0]*lat; y=PTS[i,1]+NRM[i,1]*lat
        poly=mt.body_outline(x,y,HD[i])
        near=np.where(np.hypot(WC[:,0]-x,WC[:,1]-y)<2.0)[0]
        dw=min((mt.poly_box_dist(poly,W[k]) for k in near), default=9.0)
        do=mt.poly_box_dist(poly,np.array(ob))
        m=min(dw,do)
        if m>res[0]: res=(m,round(float(lat),2),round(dw,3),round(do,3))
    return res

for world in sorted(sys.argv[1:]):
    obs=obs_boxes(world)
    rows=[]
    for ob in obs:
        dd=np.hypot(PTS[:,0]-ob[0],PTS[:,1]-ob[1]); i=int(np.argmin(dd))
        # best over a few stations spanning the obstacle
        worst=(9,None)
        for ii in range(i-5,i+6):
            r=best_offset(ii%len(PTS), ob)
            if r[0]<worst[0]: worst=(r[0],ii%len(PTS),r[1],r[2],r[3])
        rows.append(dict(obs_xy=[round(ob[0],2),round(ob[1],2)], size=[ob[2],ob[3]],
                         path_idx=i, dist_path=round(float(dd[i]),3),
                         worst_station=worst[1], best_clear=round(worst[0],3), at_lat=worst[2]))
    print(json.dumps({'world':os.path.basename(world),'n':len(obs),'rows':rows}))
