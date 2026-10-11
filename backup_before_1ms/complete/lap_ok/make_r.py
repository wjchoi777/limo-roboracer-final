src = '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node_q2.py'
dst = '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node_r.py'
s = open(src).read()
old = '        kappa, ds, heading = path_curvature(race_pts)\n'
assert s.count(old) == 1, 'pattern not found'
s = s.replace(old, "        race_pts = np.loadtxt('/root/path_R.csv', delimiter=',')\n" + old)
open(dst, 'w').write(s)
print('ok', dst)
