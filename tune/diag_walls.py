import sys, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node as rn
WS='/home/wj/LIMO_GAZEBO/ws_limo_humble'
w = rn.load_world_walls(WS+'/src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world')
d,c = rn.load_global_path(WS+'/tune/gp_m0.26.npz')
pts=d['path_xy']; nrm=d['path_normals']
for i in (190,194,197,198,200):
    x,y=pts[i]
    dd=np.maximum(np.abs(x-w[:,0])-w[:,2]/2,0)**2 + np.maximum(np.abs(y-w[:,1])-w[:,3]/2,0)**2
    dd=np.sqrt(dd)
    o=np.argsort(dd)[:6]
    print(f'idx{i} xy=({x:.2f},{y:.2f}) normal=({nrm[i,0]:+.2f},{nrm[i,1]:+.2f})')
    for j in o:
        lat=((np.array([w[j,0],w[j,1]])-pts[i])*nrm[i]).sum()
        print(f'    wall c=({w[j,0]:7.3f},{w[j,1]:7.3f}) s=({w[j,2]:.2f},{w[j,3]:.2f}) dist={dd[j]:.3f} lat={lat:+.3f}')
print('wall x range', w[:,0].min(), w[:,0].max(), 'y range', w[:,1].min(), w[:,1].max())
print('n walls', len(w), 'sizes uniq', np.unique(w[:,2:], axis=0)[:6])
