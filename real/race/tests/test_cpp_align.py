#!/usr/bin/env python3
import os
import subprocess
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REAL = os.path.dirname(RACE)
sys.path.insert(0, RACE)
import obstacles as ob
import racelib as rl
import scan_align_cpp as sac

FAILS = []
SHIPPED = {'enable': True, 'trans_range_m': 0.20, 'rot_range_rad': 0.18,
           'coarse_trans_m': 0.10, 'coarse_rot_rad': 0.06, 'fine_steps': 2,
           'wall_band_m': 0.3, 'min_points': 40, 'max_points': 200,
           'quality_floor': 0.25}


def check(name, got, want):
    ok = got == want
    print('%-66s got %-24s want %-24s %s' % (name, got, want, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def close(name, got, want, tol):
    ok = got is not None and abs(got - want) <= tol
    print('%-66s got %-24s want %-11s +-%-8s %s'
          % (name, got, want, tol, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def ensure_built():
    if os.path.isfile(sac.library_path()):
        return True, 'already built'
    script = os.path.join(RACE, 'cpp', 'build.sh')
    try:
        p = subprocess.run(['bash', script], capture_output=True, text=True, timeout=180)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, '%s: %s' % (type(exc).__name__, exc)
    if p.returncode != 0:
        return False, (p.stderr or p.stdout).strip().splitlines()[-1:]
    return os.path.isfile(sac.library_path()), 'built here'


def box_field(res=0.05, n=120, lo=20, hi=100):
    free = np.zeros((n, n), dtype=bool)
    free[lo:hi, lo:hi] = True
    return rl.WallField(free, res, (0.0, 0.0), max_dist=2.0), free, res, lo, hi


def box_points(free, res, lo, hi, step=2):
    h = free.shape[0]
    pts = []
    for py in range(lo, hi, step):
        for px in (lo, hi - 1):
            pts.append(rl.pixel_to_world(px, py, h, res, (0.0, 0.0)))
    for px in range(lo, hi, step):
        for py in (lo, hi - 1):
            pts.append(rl.pixel_to_world(px, py, h, res, (0.0, 0.0)))
    return np.array(pts)


def aligner(field, cpp, **over):
    cfg = dict(SHIPPED)
    cfg.update(over)
    cfg['cpp'] = 1 if cpp else 0
    return ob.ScanAligner(field, cfg)


def scenes():
    field, free, res, lo, hi = box_field()
    base = box_points(free, res, lo, hi)
    out = [('x+y shift', base + np.array([0.10, -0.05]), (2.5, 2.5), {}),
           ('no shift', base.copy(), (2.5, 2.5), {}),
           ('rotation only', None, (2.5, 2.5), {})]
    c, s = np.cos(0.05), np.sin(0.05)
    cx, cy = 2.5, 2.5
    rot = np.stack([cx + c * (base[:, 0] - cx) - s * (base[:, 1] - cy),
                    cy + s * (base[:, 0] - cx) + c * (base[:, 1] - cy)], axis=1)
    out[2] = ('rotation only', rot, (2.5, 2.5), {})
    rng = np.random.default_rng(7)
    for k in range(5):
        noisy = base + rng.normal(0.0, 0.03, base.shape) + rng.uniform(-0.12, 0.12, 2)
        out.append(('noisy %d' % k, noisy, (2.5, 2.5), {}))
    out.append(('no rotation search', base + np.array([0.10, -0.05]), (2.5, 2.5),
                {'rot_range_rad': 0.0, 'coarse_trans_m': 0.05, 'fine_steps': 3}))
    out.append(('three fine steps', base + np.array([-0.08, 0.06]), (2.5, 2.5),
                {'fine_steps': 3}))
    return field, out


def t_1_the_option_ships_on():
    for name in ('robot.yaml', 'default_LIMO1.yaml'):
        c = yaml.safe_load(open(os.path.join(REAL, 'config', name)))
        a = c['race']['obs2']['align']
        check('%s carries the switch' % name, 'cpp' in a, True)
        check('and it ships on', int(a['cpp']), 1)
    field, _ = scenes()
    check('off means the python path', aligner(field, False).cpp_backend, 'python')


def t_2_cpp_and_python_agree():
    built, why = ensure_built()
    print('library: %s (%s)' % (sac.library_path(), why))
    if not built:
        print('NOT BUILT (%s): only the fallback is checked' % why)
        check('an unbuilt library falls back to python', sac.status()[0], 'python')
        return
    field, cases = scenes()
    worst = 0.0
    for name, pts, origin, over in cases:
        py = aligner(field, False, **over)
        cc = aligner(field, True, **over)
        check('%-20s backend' % name, cc.cpp_backend, 'cpp')
        a = py.align(pts, origin)
        b = cc.align(pts, origin)
        close('%-20s cost' % name, cc.last['cost'], py.last['cost'], 1e-12)
        close('%-20s cost at zero' % name, cc.last['cost0'], py.last['cost0'], 1e-12)
        close('%-20s quality' % name, b[3], a[3], 1e-9)
        worst = max(worst, abs(b[3] - a[3]))
        check('%-20s applied' % name, cc.last['applied'], py.last['applied'])
        step = max(float(over.get('coarse_trans_m', SHIPPED['coarse_trans_m'])), 1e-9)
        close('%-20s dx within one coarse step' % name, b[0], a[0], step + 1e-9)
        close('%-20s dy within one coarse step' % name, b[1], a[1], step + 1e-9)
        close('%-20s dyaw within one coarse step' % name, b[2], a[2],
              max(float(over.get('coarse_rot_rad', SHIPPED['coarse_rot_rad'])), 1e-9) + 1e-9)
    print('worst quality difference over %d scenes: %.3e' % (len(cases), worst))


def t_3_cpp_is_faster():
    if not os.path.isfile(sac.library_path()):
        print('not built: skipping the timing comparison')
        return
    field, cases = scenes()
    pts, origin = cases[0][1], cases[0][2]
    out = {}
    for label, cpp in (('python', False), ('cpp', True)):
        al = aligner(field, cpp)
        al.align(pts, origin)
        t0 = time.perf_counter()
        for _ in range(60):
            al.align(pts, origin)
        out[label] = (time.perf_counter() - t0) / 60.0 * 1000.0
    print('align() per call: python %.3f ms, cpp %.3f ms, %.1fx'
          % (out['python'], out['cpp'], out['python'] / max(out['cpp'], 1e-9)))
    check('the C++ path is not slower', out['cpp'] < out['python'], True)


def t_4_a_broken_library_falls_back():
    field, cases = scenes()
    al = aligner(field, True)
    want = aligner(field, False).align(cases[0][1], cases[0][2])
    al.cpp_backend = 'cpp'
    al.cpp_clear = None
    got = al.align(cases[0][1], cases[0][2])
    check('a failed call switches to python', al.cpp_backend, 'python')
    check('and returns the python answer', got, want)
    check('the backend is reported in the last result', al.last['backend'], 'python')


def main():
    for fn in (t_1_the_option_ships_on, t_2_cpp_and_python_agree,
               t_3_cpp_is_faster, t_4_a_broken_library_falls_back):
        print('')
        print('== %s ==' % fn.__name__)
        fn()
    print('')
    if FAILS:
        print('%d FAILURES: %s' % (len(FAILS), ', '.join(FAILS)))
        return 1
    print('all checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
