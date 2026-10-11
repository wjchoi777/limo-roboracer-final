import sys, math, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node as rn
from scipy.ndimage import distance_transform_edt
WS='/home/wj/LIMO_GAZEBO/ws_limo_humble'
d,c = rn.load_global_path(sys.argv[1])
pts=d['path_xy']; nrm=d['path_normals']; k=d['path_kappa']
free,occ,res,org = rn.load_occupancy(c['map_yaml'])
walls = rn.load_world_walls(c['world_file'])
comb = rn.rasterize_walls(free,res,org,walls)
clear = distance_transform_edt(comb)*res
h=comb.shape[0]
L,R = rn.compute_track_bounds(pts,nrm,comb,res,org,max_width=3.0)
cl = np.array([rn.sample_field(clear, *[np.array([v]) for v in rn.world_to_pixel(x,y,h,res,org)])[0] for x,y in pts])
print('idx      x      y    freeL  freeR  width  mapclear  kappa')
for i in list(range(190,210)):
    print(f'{i:4d} {pts[i,0]:7.2f} {pts[i,1]:6.2f}  {L[i]:5.2f} {R[i]:6.2f} {L[i]+R[i]:6.2f}   {cl[i]:6.3f} {k[i]:+7.2f}')
print()
print(f'global: min map clearance on path={cl.min():.3f} at idx {int(np.argmin(cl))} xy={pts[int(np.argmin(cl))]}')
w=L+R
print(f'narrowest free width idx={int(np.argmin(w))} width={w.min():.2f} xy={pts[int(np.argmin(w))]}')
o=np.argsort(cl)[:12]
print('12 lowest map-clearance idx:', [(int(i),round(float(cl[i]),3),round(float(L[i]),2),round(float(R[i]),2)) for i in o])
