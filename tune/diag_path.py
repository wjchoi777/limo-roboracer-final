import sys, math, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/tune'); sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import monitor_trial as mt, race_node as rn
for npz in sys.argv[1:]:
    d,c = rn.load_global_path(npz)
    pts=d['path_xy']; k=d['path_kappa']; lb=d['left_b']; rb=d['right_b']; sp=d['path_speed']
    kmax=math.tan(0.42)/0.24
    bad=np.where(np.abs(k)>kmax)[0]
    print(f'== {npz.split("/")[-1]} margin={c["race_margin"]} max_speed={c["max_speed"]} a_lat={c["a_lat_max"]} a_long={c["a_long_max"]}')
    print(f'   kmax_steer={kmax:.2f}  n_idx over limit={len(bad)}  max|k|={np.abs(k).max():.2f}')
    if len(bad): print('   over-limit idx:', bad.tolist()[:30])
    for i in [195,196,197,198,199,200]:
        print(f'   idx{i} xy=({pts[i,0]:.2f},{pts[i,1]:.2f}) k={k[i]:+.2f} L={lb[i]:.2f} R={rb[i]:.2f} width={lb[i]+rb[i]:.2f} v={sp[i]:.2f}')
