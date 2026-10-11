import sys, math, numpy as np, itertools
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node as rn
d,c = rn.load_global_path('/home/wj/LIMO_GAZEBO/ws_limo_humble/tune/b_m26_pp800.npz')
k=d['path_kappa']; ds=d['path_ds']
KSTEER=math.tan(0.42)/0.24
rows=[]
for ms in (1.0,):
  for alat in (0.5,0.7,0.9,1.1,1.4):
    for along in (0.6,0.9,1.2,1.6):
      for yrm in (0.6,0.9,1.2,1.6,2.0):
        v=rn.velocity_profile(k.copy(), ds, ms, alat, along, 0.2, yrm)
        est=float((ds/np.maximum(v,1e-3)).sum())
        # lateral accel actually demanded, and steer angle
        alat_act=float((v**2*np.abs(k)).max())
        rows.append((round(est,2), ms, alat, along, yrm, round(float(v.min()),3), round(alat_act,2)))
rows.sort()
print('  est  ms  alat along yrm  vmin alat_act')
for r in rows[:28]: print(f'{r[0]:6.2f} {r[1]:4} {r[2]:5} {r[3]:5} {r[4]:4} {r[5]:6} {r[6]:6}')
print('...')
base=[r for r in rows if r[2]==0.5 and r[3]==0.6 and r[4]==0.6][0]
print('baseline', base)
