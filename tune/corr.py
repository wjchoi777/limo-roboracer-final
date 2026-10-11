import sys, math, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/tune'); sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import monitor_trial as mt, race_node as rn
W=mt.load_boxes(mt.Q1W,r'wall_\d+'); WC=W[:,:2]
d,c=rn.load_global_path('/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/global_path.npz')
PTS=d['path_xy']; HD=d['path_heading']; NRM=d['path_normals']; LB=d['left_b']; RB=d['right_b']
def real_room(i):
    out={}
    for sgn,nm in ((1,'L'),(-1,'R')):
        r=0.0
        for lat in np.arange(0,1.61,0.02):
            x=PTS[i,0]+NRM[i,0]*sgn*lat; y=PTS[i,1]+NRM[i,1]*sgn*lat
            poly=mt.body_outline(x,y,HD[i])
            near=np.where(np.hypot(WC[:,0]-x,WC[:,1]-y)<2.2)[0]
            dw=min((mt.poly_box_dist(poly,W[k]) for k in near), default=9.0)
            if dw<=0.0: break
            r=lat
        out[nm]=round(r,2)
    return out
print('idx   xy            exact_bounds L/R   real max |lat| with body clear (L/R)')
for i in list(range(70,130,5)):
    rr=real_room(i)
    print(f'{i:4d} ({PTS[i,0]:6.2f},{PTS[i,1]:5.2f})   {LB[i]:5.2f}/{RB[i]:5.2f}      {rr["L"]:5.2f}/{rr["R"]:5.2f}')
