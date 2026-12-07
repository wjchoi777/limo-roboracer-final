#!/usr/bin/env python3
import ctypes
import os
import signal
import subprocess
import threading

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.join(HERE, 'cpp', 'libscan_align.so')

_state = {'lib': None, 'error': None}
_load_lock = threading.Lock()


def library_path():
    return LIB


def status():
    load()
    return ('cpp' if _state['lib'] is not None else 'python', _state['error'])


def _build(cpp_dir):
    script = os.path.join(cpp_dir, 'build.sh')
    result = subprocess.run(['timeout', '--kill-after=1s', '60s', 'bash', script],
                            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, errors='replace')
    if result.returncode in (124, -signal.SIGKILL):
        return 'build.sh timed out after 60 s'
    if result.returncode:
        detail = ' '.join(result.stdout.split())
        return 'build.sh exited with status %d%s' % (
            result.returncode, ': ' + detail if detail else '')
    return None


def load():
    with _load_lock:
        if _state['lib'] is not None or _state['error'] is not None:
            return _state['lib']
        try:
            cpp_dir = os.path.dirname(LIB)
            src = os.path.join(cpp_dir, 'scan_align.cpp')
            if not os.path.isfile(LIB) or (os.path.isfile(src)
                    and os.stat(LIB).st_mtime_ns < os.stat(src).st_mtime_ns):
                _state['error'] = _build(cpp_dir)
                if _state['error'] is not None:
                    return None
            lib = ctypes.CDLL(LIB)
            fn = lib.scan_align_search
            fn.restype = ctypes.c_int
            d = ctypes.c_double
            p = ctypes.POINTER(ctypes.c_double)
            fn.argtypes = [p, ctypes.c_int, d, d, p, p, ctypes.c_int, ctypes.c_int,
                           d, d, d, d, d, d, d, d, ctypes.c_int, p]
            _state['lib'] = lib
        except (OSError, AttributeError) as exc:
            _state['error'] = '%s: %s' % (type(exc).__name__, exc)
        return _state['lib']


def _ptr(a):
    return a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))


def search(pts, cx, cy, clear, inside, resolution, origin, wall_band,
           trans_range, rot_range, coarse_trans, coarse_rot, fine_steps):
    lib = load()
    if lib is None or clear is None or inside is None:
        return None
    try:
        return _call(lib, pts, cx, cy, clear, inside, resolution, origin, wall_band,
                     trans_range, rot_range, coarse_trans, coarse_rot, fine_steps)
    except (AttributeError, TypeError, ValueError, OSError, IndexError):
        return None


def _call(lib, pts, cx, cy, clear, inside, resolution, origin, wall_band,
          trans_range, rot_range, coarse_trans, coarse_rot, fine_steps):
    p = np.ascontiguousarray(pts, dtype=np.float64)
    if p.ndim != 2 or p.shape[1] != 2 or len(p) == 0:
        return None
    if clear.shape != inside.shape or clear.dtype != np.float64:
        return None
    if not (clear.flags['C_CONTIGUOUS'] and inside.flags['C_CONTIGUOUS']):
        return None
    out = np.zeros(5, dtype=np.float64)
    rc = lib.scan_align_search(_ptr(p), int(len(p)), float(cx), float(cy),
                               _ptr(clear), _ptr(inside),
                               int(clear.shape[0]), int(clear.shape[1]),
                               float(resolution), float(origin[0]), float(origin[1]),
                               float(wall_band), float(trans_range), float(rot_range),
                               float(coarse_trans), float(coarse_rot), int(fine_steps),
                               _ptr(out))
    if rc != 0:
        return None
    return float(out[0]), float(out[1]), float(out[2]), float(out[3]), float(out[4])
