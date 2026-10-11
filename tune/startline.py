import sys, math, numpy as np
sys.path.insert(0,'/home/wj/LIMO_GAZEBO/ws_limo_humble/complete')
import race_node as rn
d,c=rn.load_global_path('/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/global_path.npz')
p=d['path_xy']; h=d['path_heading']; sp=d['path_speed']
n=len(p)
# points near x in [-0.6, 0.6] travelling +x (heading within +-60 deg of 0)
print('idx      x       y     heading(deg)  v')
cand=[]
for i in range(n):
    if -0.8 < p[i,0] < 0.8 and abs(math.degrees(math.atan2(math.sin(h[i]),math.cos(h[i])))) < 60:
        cand.append(i)
for i in cand:
    print(f'{i:4d} {p[i,0]:7.3f} {p[i,1]:7.3f}   {math.degrees(h[i]):8.2f}  {sp[i]:.2f}')
# interpolate y at x=0.0 and x=0.2
for tx in (0.0, 0.2):
    best=min(cand, key=lambda i: abs(p[i,0]-tx))
    nb = best+1 if p[best+1,0]!=p[best,0] else best+2
    t=(tx-p[best,0])/(p[nb,0]-p[best,0])
    y=p[best,1]+t*(p[nb,1]-p[best,1])
    print(f'racing line at x={tx:.2f} -> y={y:.3f} (heading {math.degrees(h[best]):.2f} deg)')
