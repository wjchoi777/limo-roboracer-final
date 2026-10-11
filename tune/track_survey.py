import sys, math, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node as rn
d,c=rn.load_global_path('/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/global_path.npz')
pts=d['path_xy']; hd=d['path_heading']; k=d['path_kappa']; lb=d['left_b']; rb=d['right_b']
n=len(pts)
# smooth kappa for classification
ks=np.convolve(np.abs(np.concatenate([k[-10:],k,k[:10]])),np.ones(21)/21,mode='valid')
print('idx    x      y    head   |k|s   L     R     width')
for i in range(0,n,20):
    print(f'{i:4d} {pts[i,0]:6.2f} {pts[i,1]:6.2f} {math.degrees(hd[i]):7.1f} {ks[i]:5.2f} {lb[i]:5.2f} {rb[i]:5.2f} {lb[i]+rb[i]:5.2f}')
print()
print('straightest (|k|s<0.1) idx ranges with width<2.2:')
cand=[i for i in range(n) if ks[i]<0.1 and (lb[i]+rb[i])<2.2]
print(cand[:80])
print('sharpest corners:', np.argsort(-ks)[:1], 'ks max', ks.max())
