import os
src = os.path.expanduser('~/gen_race2.py') if len(__import__('sys').argv) < 2 else __import__('sys').argv[1]
dst = os.path.expanduser('~/gen_race3.py') if len(__import__('sys').argv) < 3 else __import__('sys').argv[2]
s = open(src).read()
a = s.index('best = None\n')
b = s.index('\nif best is None:')
loop = '''best = None
for margin in (0.25, 0.30, 0.35):
    for iters in (1000, 3000):
        q = optimize_safe(center, nrm, walls, margin, iters, 0.3)
        Lq, cq, nq, kq = metrics(q)
        print(f'margin {margin:.2f} iters {iters:4d} RAW: length {Lq:.2f} m, min wall clr {cq:.3f}, max|kappa| {kq:.2f}', flush=True)
        for sf in (0.0, 0.002, 0.005):
            p = rn.resample_closed_curve(q, N, smooth_factor=sf * N)
            L, cw, nlow, k = metrics(p)
            ok = cw >= min(margin, c0) - 0.02 and k <= 1.5
            print(f'margin {margin:.2f} iters {iters:4d} smooth {sf:.3f}: length {L:.2f} m (lap ~{L/0.5:.1f} s), min wall clr {cw:.3f}, pts<0.25m {nlow}, max|kappa| {k:.2f} {"OK" if ok else "--"}', flush=True)
            if ok and (best is None or L < best[0]):
                best = (L, margin, f'{iters} smooth {sf}', p)
'''
s = s[:a] + loop + s[b:]
open(dst, 'w').write(s)
print('ok', dst)
