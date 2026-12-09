#!/usr/bin/env python3
import json
import math
import multiprocessing as mp
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'diag'))
import diaglib
import racelib as rl
import map_session
import official_map

MAPS_DIR = os.path.join(HERE, 'maps')


def path_cfg(cfg, fast):
    out = dict(cfg.get('race', {}).get('path', {}))
    if fast:
        out.update(cfg.get('race', {}).get('fast', {}))
    return out


def build_one(seed_pts, field, free_mask, pc, limits, seed_smooth, recenter_rounds,
              n_out, cap, widen=False, log=print):
    res, origin = field.resolution, field.origin
    margin = float(limits['half_width_plan']) + float(pc.get('safety_margin', 0.05))
    raw = np.asarray(seed_pts, dtype=np.float64)
    if int(seed_smooth) >= 3:
        raw = rl.resample_closed(raw, n_out, smooth_win=int(seed_smooth))
    center = rl.resample_closed(raw, n_out, smooth_win=int(pc.get('smooth_win_center', 9)),
                                smooth_iters=int(pc.get('smooth_iters_center', 30)))
    _, normals = rl.compute_normals(center)
    left_b, right_b = rl.track_bounds(center, normals, free_mask, res, origin)
    race = rl.optimize_raceline(center, normals, left_b, right_b, margin,
                                int(pc.get('smoothing_iterations', 0)),
                                float(pc.get('smoothing_step', 0.3)))
    race = rl.resample_closed(race, n_out, smooth_win=int(pc.get('smooth_win_race', 7)),
                              smooth_iters=int(pc.get('smooth_iters_race', 20)))
    rc_win = int(pc.get('recenter_smooth_win', 21))
    for _ in range(int(recenter_rounds)):
        _, n2 = rl.compute_normals(race)
        l2, r2 = rl.track_bounds(race, n2, free_mask, res, origin)
        off = 0.5 * (np.asarray(l2) - np.asarray(r2))
        off = rl.smooth_circ(off, rc_win)
        race = race + n2 * off[:, None]
        race = rl.resample_closed(race, n_out, smooth_win=int(pc.get('smooth_win_recenter', 5)),
                                  smooth_iters=int(pc.get('smooth_iters_recenter', 12)))
    race_iters = int(pc.get('race_iters', 3000))
    if race_iters > 0:
        _, n3 = rl.compute_normals(race)
        race = rl.optimize_smooth(field, race, n3, float(pc.get('race_margin', 0.36)),
                                  race_iters, 0.3,
                                  floor=float(pc.get('clear_floor', 0.0)))
        race = rl.resample_closed(race, n_out,
                                  smooth_iters=int(pc.get('smooth_iters_final', 8)))
    def widen_in_corridor(pts, tag):
        _, nw = rl.compute_normals(pts)
        wl, wr = rl.track_bounds(pts, nw, free_mask, res, origin, max_width=2.0,
                                 step=0.02)
        hi = np.maximum(0.0, np.asarray(wl) - margin)
        lo = np.minimum(0.0, -(np.asarray(wr) - margin))
        wide, k_wide, at = rl.min_curvature_line(
            pts, nw, lo, hi, float(pc.get('precheck_window_m', 0.18)))
        if at[0] == 'none':
            return pts
        log('corridor widening (%s): max |kappa| %.3f -> %.3f (%s win %d fraction %.2f)'
            % (tag, float(np.abs(rl.curvature_windowed(
                pts, float(pc.get('precheck_window_m', 0.18)))).max()),
               k_wide, at[0], at[1], at[2]))
        return rl.resample_closed(wide, n_out,
                                  smooth_iters=int(pc.get('smooth_iters_final', 8)))

    if widen:
        race = widen_in_corridor(race, 'corridor')
    race = rl.cap_curvature(field, race, cap, int(pc.get('kappa_rounds', 300)),
                            floor=float(pc.get('kappa_floor', 0.24)),
                            allow=float(pc.get('kappa_allow', 0.12)), log=log)
    kappa, ds, heading = rl.path_curvature(race)
    speed = rl.velocity_profile(kappa, ds, float(limits['speed_max']),
                                float(limits['a_lat_max']), float(limits['a_long_max']),
                                float(pc.get('v_floor', 0.2)),
                                float(pc.get('yaw_rate_max', 1.6)))
    _, path_normals = rl.compute_normals(race)
    lb, rb = rl.track_bounds(race, path_normals, free_mask, res, origin,
                             max_width=2.0, step=0.02)
    data = {
        'path_xy': race,
        'path_heading': heading,
        'path_speed': speed,
        'path_kappa': kappa,
        'path_ds': ds,
        'path_normals': path_normals,
        'left_b': np.asarray(lb),
        'right_b': np.asarray(rb),
    }
    sc = rl.score_candidate(field, race, heading, kappa, ds, speed, cap, path_normals,
                            free_mask, float(limits['body_length']), float(limits['body_width']))
    return data, sc


_JOB = {}


def _init_pool(seed_pts, field, free_mask, pc, limits, n_out, cap, widen):
    _JOB['args'] = (seed_pts, field, free_mask, pc, limits, n_out, cap, widen)


def _worker(variant):
    seed_pts, field, free_mask, pc, limits, n_out, cap, widen = _JOB['args']
    msgs = []
    sm, rr = variant
    try:
        data, sc = build_one(seed_pts, field, free_mask, pc, limits, sm, rr, n_out, cap,
                             widen=widen, log=msgs.append)
        sc['msgs'] = msgs
        return data, sc
    except Exception as exc:
        return None, '%s: %s' % (type(exc).__name__, exc)


def parse_variants(spec, default_rr):
    out = []
    for tok in str(spec).split(','):
        tok = tok.strip()
        if not tok:
            continue
        a, _, b = tok.partition(':')
        out.append((int(a), int(b) if b else int(default_rr)))
    return out


def main(argv=None, *, maps_dir=None):
    ap = diaglib.base_parser('build the global path from the map alone, no world file')
    ap.add_argument('--map-name', default='track', help='map directory under real/race/maps')
    ap.add_argument('--map-yaml', default=None, help='map yaml instead of the --map-name default')
    ap.add_argument('--traj', default=None, help='mapping trajectory npy instead of the default')
    ap.add_argument('--out', default=None, help='output npz instead of <map dir>/global_path.npz')
    ap.add_argument('--fast', action='store_true',
                    help='lighter settings from race.fast: fewer points, iterations and candidates')
    ap.add_argument('--time-budget', type=float, default=None,
                    help='seconds to finish in; the fallback candidate set is skipped past it')
    ap.add_argument('--seed-mode', choices=['traj', 'ridge', 'radial'], default=None)
    pose = ap.add_mutually_exclusive_group()
    pose.add_argument('--official-start', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                      help='prepare the supplied map using its start in map metres and radians')
    pose.add_argument('--rviz-start', action='store_true',
                      help='show the supplied map and read its start from RViz 2D Pose Estimate')
    ap.add_argument('--points', type=int, default=None, help='path points override')
    args = ap.parse_args(argv)
    if args.timeout is None:
        args.timeout = 1800.0
    session = diaglib.Session(args, 'precompute_real%s' % (' --fast' if args.fast else ''))
    cfg = session.cfg
    map_dir = os.path.join(MAPS_DIR if maps_dir is None else maps_dir, args.map_name)
    map_yaml = args.map_yaml or os.path.join(map_dir, 'map.yaml')
    traj_npy = args.traj or os.path.join(map_dir, 'map_traj.npy')
    out_npz = args.out or os.path.join(map_dir, 'global_path.npz')
    generation = None
    official_start = None
    if session.sim and (args.official_start is not None or args.rviz_start):
        print('PATH BUILD REFUSED: an official start requires the real-car map workflow')
        return 1
    if not session.sim:
        try:
            expected = (os.path.join(map_dir, 'map.yaml'),
                        os.path.join(map_dir, 'map_traj.npy'),
                        os.path.join(map_dir, 'global_path.npz'))
            if tuple(map(os.path.realpath, (map_yaml, traj_npy, out_npz))) != tuple(map(os.path.realpath, expected)):
                raise RuntimeError('use the current map directory for YAML, trajectory and output')
            start = args.official_start
            expected_map = None
            previous = map_session.read(map_dir)
            if args.rviz_start or start is not None or previous.get('source') == 'official':
                if args.seed_mode is not None or args.traj is not None:
                    raise ValueError('the official map generates its own route from the saved start')
            if args.rviz_start:
                import rviz_start
                directory, image = map_session.official_inputs(map_dir)
                expected_map = {path.name: map_session.digest(path)
                                for path in (directory / 'map.yaml', image)}
                map_session.request_build(map_dir)
                start = rviz_start.read_start(map_yaml, min(120., session.remaining()))
            if start is not None:
                map_session.register_official(map_dir, start, expected_map)
            generation = map_session.begin_build(map_dir)
            state = map_session.read(map_dir)
            if state.get('source') == 'official':
                official_start = np.asarray(state['official_start'], dtype=float)
        except (OSError, ValueError, RuntimeError, KeyError, TypeError, ImportError) as exc:
            print('PATH BUILD REFUSED: %s' % exc)
            return 1
    if not os.path.isfile(map_yaml):
        print('no map at %s - run mapping_real.py first' % map_yaml)
        return 2

    pc = path_cfg(cfg, args.fast)
    n_out = int(args.points or pc.get('points', 800))
    veh = cfg.get('vehicle', {})
    body = cfg.get('body', {})
    lim = cfg.get('limits', {})
    limits = {
        'half_width_plan': float(body.get('half_width_plan_m', 0.155)),
        'body_length': float(body.get('sim_length_m' if session.sim else 'length_m', 0.322)),
        'body_width': float(body.get('sim_width_m' if session.sim else 'width_m', 0.220)),
        'speed_max': float(lim.get('speed_max_mps', 1.0)),
        'a_lat_max': float(lim.get('a_lat_max', 1.4)),
        'a_long_max': float(lim.get('a_long_max', 0.6)),
        'kappa_driver_cap': float(veh.get('kappa_max_theoretical', 2.16)),
        'kappa_steer_cap': float(veh.get('kappa_max_theoretical', 2.16))
        * float(pc.get('kappa_safety_frac', 0.92)),
        'kappa_command_cap': float(cfg.get('race', {}).get('control', {})
                                   .get('kappa_max', 2.0)),
        'length_ratio_min': float(pc.get('length_ratio_min', 0.85)),
        'length_ratio_max': float(pc.get('length_ratio_max', 1.25)),
        'body_clear_min': float(pc.get('body_clear_min', 0.07)),
        'path_clear_min': float(pc.get('path_clear_min', 0.15)),
        'length_ref': 0.0,
    }

    t0 = time.time()
    print('loading map %s' % map_yaml)
    try:
        free_mask, occ_mask, res, origin, image_path = rl.load_map(map_yaml)
        if not math.isfinite(res) or res <= 0 or not np.isfinite(origin).all():
            raise ValueError('map resolution and origin must be finite, with positive resolution')
    except (OSError, ValueError, RuntimeError, KeyError, TypeError) as exc:
        print('PATH BUILD REFUSED: %s' % exc)
        return 1
    print('map %dx%d cells, resolution %.3f m, origin (%.2f, %.2f), free %d, occupied %d'
          % (free_mask.shape[1], free_mask.shape[0], res, origin[0], origin[1],
             int(free_mask.sum()), int(occ_mask.sum())))
    start_hint = _start_hint(traj_npy) if official_start is None else official_start[:2]
    hole_fill = (float(cfg.get('race', {}).get('map', {}).get('hole_fill_max_m2', 1.2))
                 if official_start is None else 0.0)
    drivable = rl.drivable_mask(
        free_mask, occ_mask, res, origin, start_hint,
        hole_fill_max_m2=hole_fill,
        log=print)
    free_mask = drivable
    field = rl.WallField(drivable, res, origin, max_dist=4.0)
    ignored_islands = []
    print('wall distance field built in %.2f s (max clearance inside the corridor %.2f m)'
          % (time.time() - t0, float(field.clear.max())))

    seed_mode = ('official' if official_start is not None
                 else args.seed_mode or str(pc.get('seed_mode', 'traj')))
    if not session.sim and seed_mode not in ('traj', 'official'):
        print('PATH BUILD REFUSED: use this mapping trajectory for a real-car path')
        return 1
    seed_pts = None
    seed_used = None
    if seed_mode == 'official':
        try:
            seed_pts, inner_point, turns = official_map.center_loop(
                field, occ_mask, official_start, limits['body_length'] * limits['body_width'])
        except ValueError as exc:
            print('PATH BUILD REFUSED: %s' % exc)
            return 1
        field, ignored_islands = official_map.ignore_small_occupied_islands(field, occ_mask, inner_point)
        free_mask = field.free
        if ignored_islands:
            print('official planning ignored %d occupied islands of at most 0.02 m²'
                  % len(ignored_islands))
        seed_used = 'official'
        limits['length_ref'] = float(rl.path_curvature(seed_pts)[1].sum())
        limits['length_ref_label'] = 'official map centre loop'
    if seed_mode == 'traj':
        seed_pts = rl.traj_seed(traj_npy, field, log=print)
        if seed_pts is not None:
            seed_used = 'traj'
            limits['length_ref'] = float(
                np.linalg.norm(np.diff(seed_pts, axis=0), axis=1).sum())
        else:
            if not session.sim:
                print('PATH BUILD REFUSED: this mapping trajectory is unusable; map again')
                return 1
            print('trajectory seed unavailable, falling back to ridge following')
            seed_mode = 'ridge'
    if seed_pts is None and seed_mode == 'ridge':
        start = _ridge_start(traj_npy, field)
        seed_pts = rl.ridge_seed(free_mask, res, origin, start[:2], start[2], log=print)
        if seed_pts is not None:
            seed_used = 'ridge'
            limits['length_ref'] = float(
                np.linalg.norm(np.diff(seed_pts, axis=0), axis=1).sum())
        else:
            print('ridge seed failed, falling back to the radial scan')
    if seed_pts is None:
        seed_pts = rl.extract_centerline(free_mask, field, res, origin)
        if len(seed_pts) < 20:
            print('CANNOT BUILD A PATH: no usable seed from the map')
            return 1
        seed_used = 'radial'
        limits['length_ref'] = float(np.linalg.norm(np.diff(seed_pts, axis=0), axis=1).sum())
    print('seed: %s, %d points, reference length %.2f m'
          % (seed_used, len(seed_pts), limits['length_ref']))

    forced = float(pc.get('kappa_cap', 0.0))
    base_cap = min(float(lim.get('path_kappa_max', 1.40)),
                   limits['a_lat_max'] / max(limits['speed_max'] ** 2, 1e-6))
    relaxed_cap = min(float(lim.get('path_kappa_max_relaxed', base_cap)),
                      limits['kappa_steer_cap'],
                      float(cfg.get('race', {}).get('control', {}).get('kappa_max', 1e9)))
    precheck = None
    if forced > 0.0:
        cap, cap_source = forced, 'config kappa_cap'
    elif int(pc.get('precheck_enable', 1)) and relaxed_cap > base_cap:
        precheck = rl.kappa_floor_estimate(
            seed_pts, field, free_mask,
            float(limits['half_width_plan']) + float(pc.get('safety_margin', 0.05)),
            step_m=float(pc.get('precheck_step_m', 0.03)),
            smooth_win=int(pc.get('smooth_win_center', 9)),
            window_m=float(pc.get('precheck_window_m', 0.18)))
        cap, which = rl.pick_kappa_cap(precheck['kappa_min_est'], base_cap, relaxed_cap)
        cap_source = 'pre-check %s' % which
        print('pre-check: narrowest corner needs |kappa| %.3f 1/m at (%.2f, %.2f) with the '
              'full %.2f m corridor (centre line %.3f, %d points, %.2f s)'
              % (precheck['kappa_min_est'], precheck['sharpest_xy'][0],
                 precheck['sharpest_xy'][1], precheck['width_min_m'],
                 precheck['kappa_seed_center'], precheck['points'], precheck['seconds']))
        print('pre-check: cap %.3f 1/m adopted (base %.3f, relaxed %.3f)'
              % (cap, base_cap, relaxed_cap))
    else:
        cap, cap_source = base_cap, 'base'
    widen = bool(precheck is not None and cap > base_cap + 1e-9
                 and int(pc.get('widen_when_relaxed', 1)))
    limits['path_kappa_cap'] = cap
    print('curvature cap %.3f 1/m from %s, reject past %.3f 1/m '
          '(driver clamp %.3f 1/m x %.2f), per-point command limit %.3f 1/m'
          % (cap, cap_source, limits['kappa_steer_cap'], limits['kappa_driver_cap'],
             float(pc.get('kappa_safety_frac', 0.92)), limits['kappa_command_cap']))

    variants = parse_variants(pc.get('candidates', '15:2'), pc.get('recenter_rounds', 2))
    if not variants:
        variants = [(int(pc.get('seed_smooth', 15)), int(pc.get('recenter_rounds', 2)))]
    fallback = parse_variants(pc.get('candidates2', ''), pc.get('recenter_rounds', 2))

    cands = []
    timings = {}

    def failures(sc):
        checked = rl.candidate_fails(sc, limits)
        if sc.get('official_problem'):
            checked.append(sc['official_problem'])
        return checked

    def run_set(vs, tag, widen_override=None, path_override=None, seed_override=None):
        if not vs:
            return []
        ts = time.time()
        results = None
        use_widen = widen if widen_override is None else widen_override
        profile = pc if path_override is None else path_override
        seed = seed_pts if seed_override is None else seed_override
        if int(pc.get('parallel', 1)) and len(vs) > 1:
            try:
                ctx = mp.get_context('fork')
                with ctx.Pool(processes=min(len(vs), mp.cpu_count()),
                              initializer=_init_pool,
                              initargs=(seed, field, free_mask, profile, limits, n_out,
                                        cap, use_widen)) as pool:
                    results = pool.map(_worker, vs)
            except Exception as exc:
                print('parallel build failed (%s: %s), running serially'
                      % (type(exc).__name__, exc))
                results = None
        if results is None:
            _init_pool(seed, field, free_mask, profile, limits, n_out, cap, use_widen)
            results = [_worker(v) for v in vs]
        timings[tag] = time.time() - ts
        out = []
        for (sm, rr), resu in zip(vs, results):
            if resu is None or resu[0] is None:
                print('candidate seed_smooth=%s recenter=%s: FAILED (%s)'
                      % (sm, rr, resu[1] if resu else 'no result'))
                continue
            data, sc = resu
            if official_start is not None:
                sc['official_problem'] = official_map.path_problem(
                    data['path_xy'], field, official_start, inner_point, turns)
            sc['corridor_widening'] = use_widen
            sc['candidate_set'] = tag
            bad = failures(sc)
            print('candidate seed_smooth=%2d recenter=%d: len=%.2f m  max|kappa|=%.2f  '
                  'body clearance=%.4f m  n<8cm=%d  path clearance=%.3f m  est=%.2f s  %s'
                  % (sm, rr, sc['length'], sc['maxk'], sc['minclr'], sc['n_lt08'],
                     sc['pathclr'], sc['est'], 'ok' if not bad else 'rejected: ' + bad[0]))
            for m in sc.pop('msgs', []):
                print('    ' + m)
            out.append((data, sc, sm, rr))
        return out

    cands = run_set(variants, 'main')
    wc = float(pc.get('center_weight', 0.0))

    def pick(cs, only_ok):
        sel = [c for c in cs if not failures(c[1])] if only_ok else list(cs)
        if not sel:
            return None
        if only_ok and official_start is not None:
            return min(sel, key=lambda c: (c[1]['est'], rl.candidate_rank(c[1], wc)))
        return min(sel, key=lambda c: rl.candidate_rank(c[1], wc))

    best = pick(cands, True)
    verdict = 'PASS'
    warnings = []
    budget_hit = False
    if best is None:
        elapsed = time.time() - t0
        if args.time_budget and elapsed > args.time_budget:
            budget_hit = True
            warnings.append('time budget %.0f s already used (%.0f s), the fallback candidate '
                            'set was skipped' % (args.time_budget, elapsed))
            print('WARNING: ' + warnings[-1])
        if not budget_hit and official_start is not None:
            offset = max(limits['half_width_plan'] + float(pc.get('safety_margin', 0.05)),
                         limits['body_width'] / 2 + limits['body_clear_min'])
            weights = official_map.local_offset_weights(seed_pts, field, limits, offset)
            if weights.any():
                centre_variant = [(int(pc.get('seed_smooth', 15)), 0)]
                _, normals = rl.compute_normals(seed_pts)
                local_normals = weights[:, None] * normals
                for factor in (1., -1., 1.5, -1.5, 2., -2.):
                    if args.time_budget and time.time() - t0 > args.time_budget:
                        break
                    shift = factor * offset
                    tag = 'official local offset %+.3f m' % shift
                    print('no candidate met the limits, trying ' + tag)
                    cands += run_set(centre_variant, tag, False,
                                     seed_override=seed_pts + shift * local_normals)
                best = pick(cands, True)
                if args.time_budget and time.time() - t0 > args.time_budget:
                    budget_hit = True
                    warnings.append('time budget %.0f s used while trying official offsets'
                                    % args.time_budget)
        if not budget_hit and fallback:
            print('comparing with the fallback set' if best is not None else
                  'no candidate met the limits, trying the fallback set')
            cands += run_set(fallback, 'fallback')
            best = pick(cands, True)
        if best is None and not budget_hit and not widen and precheck is not None \
                and cap < relaxed_cap - 1e-9:
            print('no candidate met the limits at cap %.3f 1/m, the corridor allows '
                  '%.3f - taking the relaxed cap %.3f 1/m instead'
                  % (cap, precheck['kappa_min_est'], relaxed_cap))
            cap, cap_source = relaxed_cap, 'fallback relaxed'
            limits['path_kappa_cap'] = cap
            best = pick(cands, True)
            if best is None:
                cands += run_set(variants, 'relaxed')
                best = pick(cands, True)
                if best is None and fallback:
                    cands += run_set(fallback, 'relaxed fallback')
                    best = pick(cands, True)
        if best is None and not budget_hit and not widen \
                and int(pc.get('widen_when_over_cap', 1)) and precheck is not None \
                and precheck['kappa_min_est'] <= cap + 1e-9:
            print('no candidate met the limits, retrying with corridor widening')
            widen = True
            cands += run_set(variants, 'widen')
            best = pick(cands, True)
            if best is None and fallback:
                cands += run_set(fallback, 'widen fallback')
                best = pick(cands, True)
        if best is None and not budget_hit and official_start is not None:
            cands += run_set([(int(pc.get('seed_smooth', 15)), 0)], 'official centre', False)
            best = pick(cands, True)
        if best is None and not budget_hit and not session.sim and seed_used == 'traj':
            centre_profile = path_cfg(cfg, True)
            print('no candidate met the limits, retrying near the recorded lap')
            cands += run_set([(int(centre_profile.get('seed_smooth', 15)), 0)],
                             'recorded lap', False, centre_profile)
            best = pick(cands, True)
        if best is None:
            best = pick(cands, False)
            if best is not None:
                verdict = 'WARN'
                fails = failures(best[1])
                warnings.append('no candidate met every limit, saving the best ranked one anyway')
                warnings += fails
    if best is None:
        print('CANNOT BUILD A PATH: every candidate raised an exception')
        return 1

    data, sc, sm, rr = best
    if ignored_islands:
        data['left_b'], data['right_b'] = rl.track_bounds(
            data['path_xy'], data['path_normals'], drivable, res, origin, max_width=2.0, step=0.02)
    widen = sc.get('corridor_widening', widen)
    sc['n_overk'] = int((np.abs(data['path_kappa']) > cap).sum())
    print('chosen candidate: seed_smooth=%d recenter=%d (body clearance %.4f m, max|kappa| %.2f)'
          % (sm, rr, sc['minclr'], sc['maxk']))

    meta = rl.path_meta(map_yaml, image_path, {
        'model': session.model,
        'hostname': session.host,
        'config': session.cfg_path,
        'map_name': args.map_name,
        'fast': int(bool(args.fast)),
        'seed': seed_used,
        'seed_length_m': '%.3f' % limits['length_ref'],
        'points': n_out,
        'kappa_cap': '%.4f' % cap,
        'kappa_cap_source': cap_source,
        'kappa_min_est': ('%.4f' % precheck['kappa_min_est']) if precheck else '',
        'corridor_widening': int(widen),
        'widen_when_over_cap': int(pc.get('widen_when_over_cap', 1)),
        'seed_smooth': sm,
        'recenter_rounds': rr,
        'speed_max': '%.3f' % limits['speed_max'],
        'a_lat_max': '%.3f' % limits['a_lat_max'],
        'a_long_max': '%.3f' % limits['a_long_max'],
        'half_width_plan_m': '%.3f' % limits['half_width_plan'],
        'body_length_m': '%.3f' % limits['body_length'],
        'body_width_m': '%.3f' % limits['body_width'],
        'body_mode': 'sim' if session.sim else 'real',
        'verdict': verdict,
        'warnings': ' | '.join(warnings) if warnings else '',
        'build_seconds': '%.2f' % (time.time() - t0),
    })
    rl.save_global_path(data, meta, out_npz)

    ds = data['path_ds']
    speed = data['path_speed']
    kappa = data['path_kappa']
    est = float((ds / np.maximum(speed, 1e-3)).sum())
    total = time.time() - t0
    report = {
        'model': session.model, 'hostname': session.host, 'config': session.cfg_path,
        'date': time.strftime('%Y-%m-%dT%H:%M:%S'), 'map_yaml': map_yaml,
        'map_name': args.map_name, 'fast': bool(args.fast),
        'time_budget_s': args.time_budget, 'budget_exceeded': budget_hit,
        'seed': seed_used, 'seed_length_m': limits['length_ref'],
        'ignored_occupied_island_count': len(ignored_islands),
        'ignored_occupied_islands': ignored_islands,
        'points': n_out, 'kappa_cap': cap, 'verdict': verdict, 'warnings': warnings,
        'kappa_cap_base': base_cap, 'kappa_cap_relaxed': relaxed_cap,
        'kappa_cap_source': cap_source, 'kappa_precheck': precheck,
        'corridor_widening': widen,
        'widen_when_over_cap': int(pc.get('widen_when_over_cap', 1)),
        'chosen': {'seed_smooth': sm, 'recenter_rounds': rr, 'candidate_set': sc['candidate_set']},
        'score': {k: v for k, v in sc.items() if k != 'msgs'},
        'length_m': float(ds.sum()), 'ideal_lap_s': est,
        'speed_min': float(speed.min()), 'speed_max': float(speed.max()),
        'max_kappa': float(np.abs(kappa).max()),
        'max_kappa_windowed': float(np.abs(rl.curvature_windowed(
            data['path_xy'], float(pc.get('precheck_window_m', 0.18)))).max()),
        'kappa_command_cap': limits['kappa_command_cap'],
        'kappa_window_m': float(pc.get('precheck_window_m', 0.18)),
        'candidates': [{'seed_smooth': c[2], 'recenter_rounds': c[3],
                        'score': {k: v for k, v in c[1].items() if k != 'msgs'},
                        'fails': failures(c[1])} for c in cands],
        'timings_s': timings, 'total_s': total, 'out': out_npz,
        'limits': limits,
    }
    write_report(session, report)
    if not session.sim:
        try:
            map_session.finish_build(map_dir, generation, report)
        except (OSError, ValueError, RuntimeError) as exc:
            print('PATH BUILD NOT READY: %s' % exc)
            return 1

    bar = '=' * 72
    print('')
    print('points=%d length=%.2f m  speed %.3f..%.3f m/s  max |kappa|=%.3f  ideal lap %.2f s'
          % (n_out, float(ds.sum()), speed.min(), speed.max(), np.abs(kappa).max(), est))
    print('saved %s (%d bytes) in %.2f s' % (out_npz, os.path.getsize(out_npz), total))
    print(bar)
    if verdict == 'PASS':
        print('  PASS  -  length %.2f m, max |kappa| %.2f, body clearance %.3f m, est lap %.1f s'
              % (sc['length'], sc['maxk'], sc['minclr'], est))
    else:
        if generation is not None:
            print('  WARN  -  candidate saved for diagnostics. Driving requires PASS.')
        else:
            print('  WARN  -  candidate saved for diagnostics.')
        for w in warnings:
            print('           ' + w)
    print(bar)
    print('')
    return 0


def _start_hint(traj_npy):
    if os.path.isfile(traj_npy):
        try:
            p = np.load(traj_npy)
            if len(p) > 0:
                return [float(p[0, 0]), float(p[0, 1])]
        except Exception:
            pass
    return None


def _ridge_start(traj_npy, field):
    if os.path.isfile(traj_npy):
        try:
            p = np.load(traj_npy)
            if len(p) > 2:
                yaw = float(math.atan2(p[1, 1] - p[0, 1], p[1, 0] - p[0, 0]))
                return [float(p[0, 0]), float(p[0, 1]), yaw]
        except Exception:
            pass
    ys, xs = np.nonzero(field.free)
    h = field.shape[0]
    j = int(np.argmax(field.clear[ys, xs]))
    x, y = rl.pixel_to_world(xs[j], ys[j], h, field.resolution, field.origin)
    return [x, y, 0.0]


def write_report(session, r):
    with open(session.path('precompute_real.json'), 'w') as fh:
        json.dump(r, fh, indent=2, default=str)
    f = diaglib.fmt
    tag = ' (--fast)' if r['fast'] else ''
    L = ['# precompute_real%s - %s @ %s' % (tag, r['model'], r['hostname']), '',
         '- date: %s' % r['date'],
         '- config: `%s`' % r['config'],
         '- map: `%s`' % r['map_yaml'],
         '- seed: **%s**, reference length %s m' % (r['seed'], f(r['seed_length_m'], 2)),
         '- path points %d, curvature cap %s 1/m from %s'
         % (r['points'], f(r['kappa_cap']), r.get('kappa_cap_source', 'base')),
         '- verdict: **%s**' % r['verdict'],
         '- total %s s (per candidate set: %s)'
         % (f(r['total_s'], 2), ', '.join('%s %ss' % (k, f(v, 2))
                                          for k, v in (r['timings_s'] or {}).items())),
         '']
    if r['time_budget_s']:
        L.append('- time budget %s s, exceeded: %s' % (f(r['time_budget_s'], 0),
                                                       r['budget_exceeded']))
        L.append('')
    if r['seed'] == 'official':
        L.append('- Occupied islands ignored during planning: %d'
                 % r['ignored_occupied_island_count'])
        for island in r['ignored_occupied_islands']:
            L.append('  - (%.3f, %.3f) m, area %.4f m²'
                     % (*island['xy_m'], island['area_m2']))
        L.append('')
    pk = r.get('kappa_precheck')
    if pk:
        L.append('## curvature cap pre-check')
        L.append('')
        L.append('- estimated smallest |kappa| the corridor allows: **%s 1/m** '
                 '(seed centre line %s 1/m)'
                 % (f(pk['kappa_min_est']), f(pk['kappa_seed_center'])))
        L.append('- adopted cap **%s 1/m** (base %s, relaxed %s, source %s)'
                 % (f(r['kappa_cap']), f(r['kappa_cap_base']), f(r['kappa_cap_relaxed']),
                    r.get('kappa_cap_source', 'base')))
        L.append('- corridor widening in the build: **%s**, widening when a candidate '
                 'passes the cap: **%s**'
                 % ('on' if r.get('corridor_widening') else 'off',
                    'on' if r.get('widen_when_over_cap') else 'off'))
        L.append('- pre-check took **%s s** on %s points, corridor %s..%s m wide'
                 % (f(pk['seconds'], 2), pk['points'], f(pk['width_min_m']),
                    f(pk['width_mean_m'])))
        L.append('- sharpest point (%s, %s), widening profile %s win %s fraction %s'
                 % (f(pk['sharpest_xy'][0], 2), f(pk['sharpest_xy'][1], 2),
                    pk['widen_profile'], pk['widen_smooth_win'],
                    f(pk['widen_fraction'], 2)))
        L.append('')
    if r['warnings']:
        L.append('## warnings')
        L.append('')
        for w in r['warnings']:
            L.append('- **%s**' % w)
        L.append('')
    L.append('## chosen path')
    L.append('')
    sc = r['score']
    L.append('- candidate %s, seed_smooth=%s recenter=%s'
             % (r['chosen']['candidate_set'], r['chosen']['seed_smooth'],
                r['chosen']['recenter_rounds']))
    L.append('- length %s m, ideal lap %s s, speed %s..%s m/s'
             % (f(r['length_m'], 2), f(r['ideal_lap_s'], 2), f(r['speed_min']), f(r['speed_max'])))
    L.append('- per-point max |kappa| %s 1/m (the gated value), points over the cap %s'
             % (f(r['max_kappa']), sc.get('n_overk')))
    L.append('- windowed max |kappa| %s 1/m over %s m, per-point command limit %s 1/m'
             % (f(r.get('max_kappa_windowed')), f(r.get('kappa_window_m'), 2),
                f(r.get('kappa_command_cap'))))
    L.append('- body clearance min %s m, points under 8 cm %s'
             % (f(sc.get('minclr'), 4), sc.get('n_lt08')))
    L.append('- path centre clearance to the nearest non-free cell: %s m'
             % f(sc.get('pathclr')))
    L.append('')
    L.append('## candidates')
    L.append('')
    L.append('| set | seed_smooth | recenter | length m | max kappa | body clr m | n<8cm | path clr m | est s | verdict |')
    L.append('|---|---|---|---|---|---|---|---|---|---|')
    for c in r['candidates']:
        s = c['score']
        L.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |'
                 % (s['candidate_set'], c['seed_smooth'], c['recenter_rounds'], f(s['length'], 2), f(s['maxk'], 2),
                    f(s['minclr'], 4), s['n_lt08'], f(s['pathclr'], 3), f(s['est'], 2),
                    'ok' if not c['fails'] else c['fails'][0]))
    L.append('')
    L.append('- output: `%s`' % r['out'])
    L.append('')
    with open(session.path('precompute_real.md'), 'w') as fh:
        fh.write('\n'.join(L))


if __name__ == '__main__':
    sys.exit(main())
