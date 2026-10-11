import sys, math, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node as rn
d,c = rn.load_global_path('/home/wj/LIMO_GAZEBO/ws_limo_humble/tune/b_m26_pp800.npz')
k=d['path_kappa']; ds=d['path_ds']
print('alat along  yrm   est   vmin')
for alat,along,yrm in [(0.5,0.6,0.6),(0.5,0.6,0.9),(0.5,0.6,1.2),(0.5,0.9,1.2),(0.5,1.2,1.2),
                       (0.7,0.6,1.2),(0.7,0.9,1.2),(0.9,0.9,1.2),(0.9,1.2,1.2),(1.1,1.2,1.6),(1.4,1.2,1.6)]:
    v=rn.velocity_profile(k.copy(), ds, 1.0, alat, along, 0.2, yrm)
    print(f'{alat:4} {along:5} {yrm:4}  {float((ds/np.maximum(v,1e-3)).sum()):5.2f} {v.min():5.3f}')
