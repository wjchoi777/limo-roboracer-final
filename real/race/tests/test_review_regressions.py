#!/usr/bin/env python3
"""Review regressions: exercise callbacks and their ordering without a robot."""
import ast
from collections import deque
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import types
import unittest
from unittest.mock import patch

import numpy as np
import yaml

RACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RACE), str(RACE.parent / 'diag'), str(RACE / 'tests')]
import race_node_real as rn
import racelib as rl
import obstacles as ob
import quick_calib
from test_safety import FakeNode, base_state, circle_path, make_checker

S = types.SimpleNamespace


def snap(t=100., obs=None, dynamic=(), cap=.8):
    return rn.build_snapshot(20, np.arange(20), np.zeros(20), np.full(20, cap),
                             .8, {'action': 'none'}, t, t, t, [], obs, dynamic)


class ReviewRegressions(unittest.TestCase):
    def test_captured_rejoin_checks_slower_speeds_before_declaring_no_route(self):
        import json
        with np.load(RACE/'tests/fixtures/static012_slow_recovery.npz') as d:
            cfg=json.loads(str(d['cfg']));r=cfg['race']['obs2']['rejoin']
            field=rl.WallField(d['field_free'],float(d['resolution']),d['origin'])
            path={k:d[k] for k in ('path_xy','path_normals','path_heading','path_ds')}
            ctl=dict(cfg['race']['control'],lookahead_min=cfg['race']['control']['lookahead_min_m'],
                     avoid_control=cfg['race']['obs2']['avoid_control'])
            checker=ob.TrajectoryChecker(path,field,ctl,{'length':.37,'width':.31},
                                        cfg['race']['obs2']['rollout'])
            pose=d['pose'];obs=d['obs_pts'];cur=ob.solid_body_obstacle_distance(pose,.37,.31,obs)
            n=S(max_lat_err_seen=0.,rejoin_armed=True,rejoin_clear=r['clear_lat_err_m'],
                rejoin_trigger=r['trigger_lat_err_m'],rejoin_state='off',lat_i=0.,depart_events=[],
                nearest_idx=int(d['start_idx']),log=lambda _:None,rejoin_speed=r['speed_mps'],
                rejoin_events=[],run_time=lambda:0.,rejoin_pick_target=lambda *a:None,
                rejoin_obs_pts=obs,rejoin_snap_off=d['offset'],moved_window_m=1.,motion_eps=.03,
                rejoin_blocked_since=None,rejoin_block_s=10.,checker=checker,v_meas=float(d['v']),
                kappa_prev=float(d['kappa0']),rejoin_horizon=r['rollout_horizon_s'],
                rejoin_obs_margin=r['obstacle_clear_m'],rejoin_margin=r['footprint_clear_m'],
                body_obs_clr=cur,recovery_dynamic=d['dynamic_objects'],
                recovery_dynamic_age=float(d['dynamic_age']),dynguard=S(clear_min=.18),
                cfg=cfg,rejoin_avoiding=False,v_min=.1)
            with patch.object(rn.time,'monotonic',return_value=0.):
                result=rn.RaceNodeReal.rejoin_tick(n,0.,pose,-.736)
            self.assertTrue(result['profile'])
            self.assertEqual(result['speed'],.1)
            # A validated low-speed route is a cap, not an unconditional creep:
            # adding an intersecting moving object invalidates it next tick.
            n.recovery_dynamic=[(*pose[:2],0.,0.,.2)]
            with patch.object(rn.time,'monotonic',return_value=0.):
                self.assertFalse(rn.RaceNodeReal.rejoin_tick(n,1.,pose,-.736)['reachable'])

    def test_simulator_curvature_limit_matches_adapter_and_leaves_real_config_intact(self):
        import importlib.util
        import xml.etree.ElementTree as ET
        source=RACE.parents[1]/'src/limo_ros2/limo_car/scripts/ackermann_twist_adapter.py'
        spec=importlib.util.spec_from_file_location('preflight_adapter_contract',source)
        adapter=importlib.util.module_from_spec(spec);spec.loader.exec_module(adapter)
        tree=ET.parse(RACE.parents[1]/'src/limo_ros2/limo_car/gazebo/ackermann.xacro').getroot()
        wheelbase=next(float(p.get('value')) for p in tree if p.get('name')=='wheelbase')
        model_limit=float(tree.find('.//max_steer').text)
        for file in ('default_PRO.yaml','default_LIMO1.yaml','first_drive_PRO.yaml'):
            cfg=yaml.safe_load((RACE.parent/'config'/file).read_text())
            original=cfg['race']['control']['kappa_max']
            real=rn.effective_race_config(cfg,False)
            sim=rn.effective_race_config(cfg,True)
            self.assertEqual(real['race']['control']['kappa_max'],original)
            self.assertEqual(cfg['race']['control']['kappa_max'],original)
            cap=sim['race']['control']['kappa_max']
            self.assertLessEqual(cap,math.tan(model_limit)/wheelbase)
            for speed in (.2,.8):
                for kappa in (-cap,cap):
                    _,angle=adapter.convert_twist(speed,speed*kappa)
                    self.assertAlmostEqual(math.tan(angle)/wheelbase,kappa)
            for bad in (0.,float('nan'),float('inf'),2.):
                cfg['race']['control']['sim_kappa_max']=bad
                with self.assertRaises(ValueError):rn.effective_race_config(cfg,True)
                self.assertEqual(rn.effective_race_config(cfg,False)['race']['control']['kappa_max'],original)

    def test_simulation_node_and_checker_share_effective_curvature_limit(self):
        import rclpy
        cfg=yaml.safe_load((RACE.parent/'config/default_PRO.yaml').read_text())
        cfg['topics']['cmd_vel']='/review_only/cmd_vel'
        args=S(mode='q1',allow_reverse=False,no_avoid=False,sim=True,gt_topic=None,
               yes=True,force=False,laps=0,stall_timeout=0.,duration=None)
        path=circle_path();path['meta']={'a_lat_max':1.4};path['field']=make_checker(path).field
        path['odom_topic']='/review_only/odom'
        rclpy.init()
        n=rn.RaceNodeReal(S(sim=True,cfg=cfg),args,path)
        try:
            self.assertEqual(n.kappa_max,1.8)
            self.assertEqual(n.checker.kappa_max,n.kappa_max)
            self.assertEqual(n.cfg['race']['control']['kappa_max'],n.kappa_max)
            self.assertEqual(cfg['race']['control']['kappa_max'],2.)
        finally:
            n.kb.stop();n.kb.join(1.);n.destroy_node();rclpy.shutdown()

    def test_saved_static012_can_recover_along_route_when_no_fixed_target_is_reachable(self):
        import json
        with np.load(RACE/'tests/fixtures/static012_recovery.npz') as d:
            cfg=json.loads(str(d['cfg']))
            path={k:d[k] for k in ('path_xy','path_normals','path_heading','path_ds',
                                  'path_kappa','left_b','right_b')}
            ctl=dict(cfg['race']['control'],lookahead_min=cfg['race']['control']['lookahead_min_m'],
                     avoid_control=cfg['race']['obs2']['avoid_control'])
            field=rl.WallField(d['field_free'],float(d['resolution']),d['origin'])
            checker=ob.TrajectoryChecker(path,field,ctl,{'length':.37,'width':.31},
                                        cfg['race']['obs2']['rollout'])
            r=cfg['race']['obs2']['rejoin'];dy=cfg['race']['obs2']['dynamic']
            pose=d['pose'];obs=d['obs_pts'];off=d['offset'];idx=int(d['start_idx'])
            cur=ob.solid_body_obstacle_distance(pose,.37,.31,obs)
            n=S(checker=checker,field=field,n_path=len(off),nearest_idx=idx,
                rejoin_search_m=r['search_ahead_m'],planner=S(mean_ds=float(path['path_ds'].mean())),
                path_xy=path['path_xy'],path_normals=path['path_normals'],
                path_heading=path['path_heading'],body_len=.37,body_wid=.31,
                kappa_max=ctl['kappa_max'],rejoin_speed=r['speed_mps'],v_meas=float(d['v']),
                kappa_prev=float(d['kappa0']),rejoin_horizon=r['rollout_horizon_s'],
                rejoin_margin=r['footprint_clear_m'],rejoin_obs_margin=r['obstacle_clear_m'],
                body_obs_clr=cur,recovery_dynamic=d['dynamic_objects'],
                recovery_dynamic_age=float(d['dynamic_age']),plan_age_now=.1,cfg=cfg,
                dynguard=S(horizon_s=dy['horizon_s'],clear_min=dy['clear_min_m']))
            # Disable scheduling deadlines ONLY in this geometry regression:
            # confirm all targets are rejected, not just an expired test budget.
            with patch.object(rn.time,'monotonic',return_value=0.):
                self.assertIsNone(rn.RaceNodeReal.rejoin_pick_target(n,pose,0.,obs,off))
            kw=dict(checker=checker,pose=pose,offset=off,start_idx=idx,speed=n.rejoin_speed,
                measured_speed=n.v_meas,kappa0=n.kappa_prev,horizon=n.rejoin_horizon,
                obs_pts=obs,obs_margin=n.rejoin_obs_margin,wall_margin=n.rejoin_margin,
                current_clear=cur,dynamic_obstacles=n.recovery_dynamic,
                dynamic_margin=dy['clear_min_m'],age=n.recovery_dynamic_age,
                accel=cfg['limits']['a_long_max'],avoiding=True)
            self.assertTrue(rn.profile_rejoin_is_safe(**kw))
            self.assertFalse(rn.profile_rejoin_is_safe(**dict(kw,deadline=0.)))
            self.assertFalse(rn.profile_rejoin_is_safe(**dict(kw,obs_pts=np.array([pose[:2]]))))
            self.assertFalse(rn.profile_rejoin_is_safe(**dict(kw,
                dynamic_obstacles=[(*pose[:2],0.,0.,.2)])))
            self.assertFalse(rn.profile_rejoin_is_safe(**dict(kw,measured_speed=float('nan'))))

    def test_profile_recovery_is_reproved_each_tick_and_does_not_reuse_a_pass(self):
        n=S(max_lat_err_seen=0.,rejoin_armed=True,rejoin_clear=.15,rejoin_trigger=.35,
            rejoin_state='off',lat_i=.1,depart_events=[],nearest_idx=20,log=lambda _:None,
            rejoin_speed=.3,rejoin_events=[],run_time=lambda:0.,rejoin_pick_target=lambda *a:None,
            rejoin_obs_pts=np.empty((0,2)),rejoin_snap_off=np.zeros(800),
            moved_window_m=1.,motion_eps=.03,rejoin_blocked_since=None,rejoin_block_s=10.,
            checker=S(),v_meas=0.,kappa_prev=0.,rejoin_horizon=5.,rejoin_obs_margin=.1,
            rejoin_margin=.03,body_obs_clr=1.,recovery_dynamic=(),recovery_dynamic_age=.1,
            dynguard=S(clear_min=.18),cfg={'limits':{'a_long_max':.6}},rejoin_avoiding=True)
        with patch.object(rn,'profile_rejoin_is_safe',return_value=True) as proof:
            self.assertTrue(rn.RaceNodeReal.rejoin_tick(n,0.,(0.,0.,0.),.5)['profile'])
            n.rejoin_snap_off=np.full(800,.3)
            self.assertTrue(rn.RaceNodeReal.rejoin_tick(n,1.,(0.,0.,0.),.4)['profile'])
            self.assertIs(proof.call_args.args[2],n.rejoin_snap_off)
            proof.return_value=False
            proof.reset_mock()
            self.assertFalse(rn.RaceNodeReal.rejoin_tick(n,2.,(0.,0.,0.),.4)['reachable'])
            self.assertFalse(n.rejoin_profile_active)
            self.assertEqual(proof.call_count,4)
            self.assertEqual(len({c.kwargs['deadline'] for c in proof.call_args_list}),1)

    def test_debug_ring_preserves_late_failure_without_blocking_on_full_queue(self):
        import queue
        n=S(args=S(debug_plans=True),raw_guard_context={'points':((1.,2.),)},
            raw_debug_queue=queue.Queue(maxsize=1),control_debug_queue=queue.Queue(maxsize=1),
            v_meas=.2,recovery_dynamic_age=.1,body_len=.37,body_wid=.31,
            rejoin_state='forward',stop_reasons=['rejoin_blocked'])
        for sequence in range(35):
            with patch.object(rn.time,'monotonic',return_value=3.*sequence):
                rn.RaceNodeReal.queue_raw_debug(n,'raw_obstacle')
                rn.RaceNodeReal.queue_control_debug(n,snap(),(0.,0.,0.),0,0.,0.,(1.,0.),0.)
            # A full queue, even after the rate limit elapsed, cannot block
            # the controller or consume a ring position.
            with patch.object(rn.time,'monotonic',return_value=3.*sequence+2.1):
                rn.RaceNodeReal.queue_raw_debug(n,'second')
                rn.RaceNodeReal.queue_control_debug(n,snap(),(0.,0.,0.),0,0.,0.,(1.,0.),0.)
            for q in (n.raw_debug_queue,n.control_debug_queue):
                data=q.get_nowait()
                self.assertEqual(data['index'],sequence%16)
                self.assertEqual(data['sequence'],sequence)
                self.assertTrue(q.empty())
        self.assertEqual(n._raw_debug_count,35)
        self.assertEqual(n._control_debug_count,35)

    def test_estop_callback_and_keyboard_require_new_go(self):
        n = FakeNode()
        n.set_estop = types.MethodType(rn.RaceNodeReal.set_estop, n)
        rn.RaceNodeReal.on_estop(n, S(data=True))
        rn.RaceNodeReal.on_estop(n, S(data=False))
        n.publish_cmd(.6, .1)
        self.assertEqual(n.last_cmd, (0., 0.))
        n.kb = S(take=lambda: ['go'])
        rn.RaceNodeReal.handle_keys(n)
        n.publish_cmd(.6, .1)
        self.assertGreater(n.last_cmd[0], 0.)
        n.kb = S(take=lambda: ['e', 'e'])
        rn.RaceNodeReal.handle_keys(n)
        n.publish_cmd(.6, .1)
        self.assertEqual(n.last_cmd, (0., 0.))

    def test_estop_release_and_output_are_atomic(self):
        n = FakeNode()
        n.set_estop = types.MethodType(rn.RaceNodeReal.set_estop, n)
        n.set_estop(True)
        entered, published = threading.Event(), threading.Event()
        class Pub:
            def publish(self, msg):
                entered.set()
                self.test.assertFalse(published.wait(.03))
            test = self
        n.cmd_pub = Pub()
        def drive():
            entered.wait(1)
            n.publish_cmd(.6, .1)
            published.set()
        # Block just the release's zero publication; a concurrent command must wait.
        worker = threading.Thread(target=drive)
        worker.start()
        n.set_estop(False)
        n.cmd_pub = S(publish=lambda msg: None)
        worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertEqual(n.last_cmd, (0., 0.))

    def test_estop_publishes_zero_before_waiting_for_a_plan_lock(self):
        n=FakeNode();n.plan=snap();n.planning_input=('old',)
        zero=threading.Event()
        n.cmd_pub=S(publish=lambda msg:zero.set())
        n.plan_lock.acquire()
        worker=threading.Thread(target=lambda:rn.RaceNodeReal.set_estop(n,True),daemon=True)
        worker.start()
        try:
            self.assertTrue(zero.wait(.5))
            self.assertTrue(n.estop)
            self.assertFalse(n.started)
            self.assertTrue(worker.is_alive())
        finally:
            n.plan_lock.release();worker.join(1.)
        self.assertFalse(worker.is_alive())
        self.assertIsNone(n.plan)
        self.assertIsNone(n.planning_input)

    def test_signal_handler_returns_while_output_lock_is_owned(self):
        tree = ast.parse(Path(rn.__file__).read_text())
        main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
        handler = next(n for n in main.body if isinstance(n, ast.FunctionDef) and n.name == '_on_term')
        n = FakeNode()
        box = {'node': n}
        env = {'_stop_box': box}
        exec(compile(ast.Module(body=[handler], type_ignores=[]), 'handler', 'exec'), env)
        old = signal.signal(signal.SIGTERM, env['_on_term'])
        def deadline(signum, frame):
            raise TimeoutError('signal handler blocked on its own output lock')
        old_alarm = signal.signal(signal.SIGALRM, deadline)
        signal.alarm(2)
        try:
            with n.out_lock:
                signal.raise_signal(signal.SIGTERM)
                signal.raise_signal(signal.SIGTERM)
            n.publish_cmd(.6, .1)
            self.assertEqual(n.last_cmd, (0., 0.))
            self.assertEqual(box['signal'], signal.SIGTERM)
        finally:
            signal.alarm(0)
            signal.signal(signal.SIGALRM, old_alarm)
            signal.signal(signal.SIGTERM, old)

    def test_blocked_reason_clears_when_a_feasible_plan_arrives(self):
        self.assertEqual(rn.decide_speed(base_state(plan_cap=0.))[0], 0.)
        v, why = rn.decide_speed(base_state(plan_cap=.5))
        self.assertGreater(v, 0.)
        self.assertEqual(why, [])
        self.assertEqual(rn.decide_speed(base_state(rejoining=True, rejoin_reachable=False))[0], 0.)

    def test_rejoin_speed_cap_survives_gain_and_minimum_speed(self):
        for gain, minimum in ((2., .1), (1., .5), (2., .5)):
            v, why = rn.decide_speed(base_state(
                rejoining=True, plan_cap=0., rejoin_speed=.3,
                rejoin_reachable=True, v_gain=gain, v_min=minimum))
            self.assertEqual(why, [])
            self.assertAlmostEqual(v, .3)
        v,_=rn.decide_speed(base_state(v_arc=np.float64(.35),
                                       plan_cap=np.float64(.35)))
        self.assertIs(type(v),float)

    def test_rejoin_close_escape_never_accepts_solid_body_contact(self):
        for current in (0., .01, .02, .1, float('inf')):
            self.assertFalse(rn.rejoin_is_safe(0., .5, .1, .03,
                                              cur_obs_clear=current))
        self.assertFalse(rn.rejoin_is_safe(.2, .5, .1, .03, cur_obs_clear=-1.))
        self.assertFalse(rn.rejoin_is_safe(.2, .5, .1, .03, cur_obs_clear=float('nan')))
        for yaw in (0., math.pi / 2., -math.pi):
            inside = np.array([[0., 0.]])
            self.assertEqual(ob.solid_body_obstacle_distance(
                (0., 0., yaw), .37, .31, inside), 0.)
        self.assertAlmostEqual(ob.solid_body_obstacle_distance(
            (0., 0., 0.), .37, .31, np.array([[.235, 0.]])), .05)

    def test_blocked_plan_recovery_does_not_clear_into_the_same_blocked_plan(self):
        n=S(max_lat_err_seen=0.,rejoin_armed=True,rejoin_clear=.15,
            rejoin_trigger=.35,rejoin_state='off',lat_i=.1,depart_events=[],
            nearest_idx=20,log=lambda _:None,rejoin_speed=.3,rejoin_events=[],
            run_time=lambda:0.,rejoin_pick_target=lambda *a:(22,.2,0.),
            rejoin_obs_pts=np.empty((0,2)),rejoin_snap_off=np.zeros(800),
            moved_window_m=1.,motion_eps=.03,rejoin_blocked_since=None,
            rejoin_block_s=1.5)
        self.assertIsNone(rn.RaceNodeReal.rejoin_tick(n,0.,(0.,0.,0.),0.))
        self.assertTrue(rn.RaceNodeReal.rejoin_tick(n,1.,(0.,0.,0.),0.,True)['reachable'])
        self.assertEqual(n.rejoin_state,'forward')
        self.assertEqual(n.rejoin_events[-1]['cause'],'blocked_plan')
        self.assertTrue(rn.RaceNodeReal.rejoin_tick(n,2.,(0.,0.,0.),0.,True)['reachable'])
        self.assertEqual(n.rejoin_state,'forward')
        for heading in (.9, -.9, float('nan'), float('inf')):
            self.assertTrue(rn.RaceNodeReal.rejoin_tick(
                n,3.,(0.,0.,0.),.01,False,heading)['reachable'])
            self.assertEqual(n.rejoin_state,'forward')
        self.assertIsNone(rn.RaceNodeReal.rejoin_tick(n,4.,(0.,0.,0.),.01,False,.1))
        self.assertEqual(n.rejoin_state,'off')

    def test_snapshot_copies_all_geometry(self):
        obs = np.array([[1., 2.]])
        dynamic = [[1., 2., .3, 0., .2]]
        s = snap(obs=obs, dynamic=dynamic)
        obs[:] = 99.
        dynamic[0][0] = 99.
        self.assertEqual(s.obs_pts[0, 0], 1.)
        self.assertEqual(s.dynamic_obstacles[0][0], 1.)
        with self.assertRaises(ValueError):
            s.offset[0] = 3.

    def test_reverse_abort_uses_fresh_plan_and_takes_the_entire_tick(self):
        calls = []
        n = S(stuck_enable=True, allow_reverse=True, stuck_state='reversing',
              path_progress_m=0., stuck_from=(0., 0., 0.), reverse_target_m=.3,
              reverse_stop_dist_m=.1, rejoin_obs_pts=np.empty((0, 2)),
              rear_swept_clear=lambda *a: 1., escape_margin_m=.02,
              plan_age_now=100., plan_stop_after=1.5, scan_stop_after=1.,
              reverse_used_m=0., reverse_aborts=0, stuck_events=[],
              halt=lambda: calls.append('halt'), log=lambda _: None,
              run_time=lambda: 0., publish_cmd=lambda *a: calls.append(a))
        taken = rn.RaceNodeReal.stuck_tick(n, 100., [0., 0., 0.], snap(0.), .1)
        self.assertTrue(taken)
        self.assertEqual(calls, ['halt'])
        self.assertEqual(n.stuck_v_cmd, 0.)
        n.stuck_state = 'reversing'
        n.plan_age_now = .1
        self.assertTrue(rn.RaceNodeReal.stuck_tick(n, 100., [0., 0., 0.], snap(), 2.))
        self.assertEqual(calls, ['halt', 'halt'])

    def test_reverse_sweep_checks_curved_tail_and_stopping_distance(self):
        observed = []
        checker = S(length=.322, width=.22,
                    clearances=lambda traj, obs, stride, **kw: (observed.extend(traj) or 1., 1.))
        n = S(checker=checker, stuck_kappa_cmd=1.2, stuck_state='reversing',
              stuck_rev_v=.15, recovery_dynamic=(), plan_age_now=.1)
        rn.RaceNodeReal.rear_swept_clear(n, [0., 0., 0.], .4, np.empty((0, 2)))
        self.assertAlmostEqual(observed[-1][3], -.48)
        self.assertAlmostEqual(observed[-1][0], .4 / .15)
        self.assertGreater(observed[-1][2], .08)

    def test_rejoin_exception_rejects_target(self):
        path = circle_path()
        n = S(n_path=800, rejoin_search_m=.4, planner=S(mean_ds=.05), nearest_idx=400,
              path_xy=path['path_xy'], path_heading=path['path_heading'],
              path_normals=path['path_normals'],
              body_len=.19, body_wid=.31, field=S(clearance_pts=lambda fp: np.ones(len(fp))),
              rejoin_margin=.03, kappa_max=2., checker=make_checker(path),
              rejoin_obs_margin=.1, body_obs_clr=1., v_meas=0., rejoin_speed=.3,
              kappa_prev=0., rejoin_horizon=2.5, recovery_dynamic=(), plan_age_now=0.)
        pose = [*path['path_xy'][400], float(path['path_heading'][400])]
        with patch.object(rn, 'rejoin_path_clear', side_effect=ValueError('bad geometry')):
            self.assertIsNone(rn.RaceNodeReal.rejoin_pick_target(n, pose, .4))
        self.assertFalse(rn.rejoin_is_safe(float('nan'), .5, .1, .03))

    def test_rejoin_target_is_on_the_same_offset_path(self):
        path = circle_path()
        n = S(n_path=800, rejoin_search_m=.4, planner=S(mean_ds=.05), nearest_idx=400,
              path_xy=path['path_xy'], path_heading=path['path_heading'],
              path_normals=path['path_normals'], body_len=.19, body_wid=.31,
              field=S(clearance_pts=lambda fp: np.ones(len(fp))),
              rejoin_margin=.03, kappa_max=2., checker=make_checker(path),
              rejoin_obs_margin=.1, body_obs_clr=1., v_meas=0., rejoin_speed=.3,
              kappa_prev=0., rejoin_horizon=2.5, recovery_dynamic=(), plan_age_now=0.)
        offsets = np.full(800, .5)
        pose = [*(path['path_xy'][400] + .5 * path['path_normals'][400]),
                float(path['path_heading'][400])]
        with patch.object(rn, 'rejoin_path_clear', return_value=(1., 1.)) as validate:
            chosen = rn.RaceNodeReal.rejoin_pick_target(n, pose, .4, snap_off=offsets)
            self.assertIsNotNone(chosen)
            i = chosen[0]
            np.testing.assert_allclose(validate.call_args[0][2],
                                       path['path_xy'][i] + .5 * path['path_normals'][i])

    def test_rejoin_reaches_target_and_respects_slew(self):
        ch = make_checker(circle_path())
        traj = rn.target_trajectory(ch, [0., 0., 0.], (1., 1.), .3, -1., 9.)
        self.assertIsNotNone(traj)
        self.assertLess(math.hypot(traj[-1][1] - 1., traj[-1][2] - 1.), .031)
        # The first heading change still follows the initial right steering.
        self.assertLess(traj[1][3], 0.)
        self.assertIsNone(rn.target_trajectory(ch, [0., 0., 0.], (3., 0.), .3, 0., .5))
        self.assertEqual(rn.rejoin_path_clear(ch, [0., 0., 0.], (1., 1.),
            np.empty((0, 2)), deadline=0.), (-1., -1.))

    def test_dynamic_obstacle_is_checked_at_arrival_time(self):
        ch = make_checker(circle_path())
        traj = [(0., 0., 0., 0.), (1., .3, 0., 0.)]
        dynamic = ((.3, 1., 0., -1., .2),)
        oc, _ = rn.trajectory_clearances(ch, traj, np.empty((0, 2)), dynamic)
        self.assertLess(oc, 0.)

    def test_final_rejoin_prediction_does_not_stop_instantly_at_target(self):
        ch=make_checker(circle_path())
        for initial, target_speed in ((.3,None),(.3,.1)):
            trajectory=rn.target_trajectory(ch,(0.,0.,0.),(.06,0.),initial,0.,2.,
                require_reach=False,v_target=target_speed,accel=.6)
            self.assertGreater(trajectory[-1][1],.2)
            # A static object beyond the first target is still checked.
            oc,_=rn.trajectory_clearances(ch,trajectory,np.array([[.25,0.]]))
            self.assertEqual(oc,0.)

    def test_rejoin_search_skips_reachable_target_with_unsafe_continuation(self):
        field=S(clearance=lambda x,y:np.ones(len(x)),
                clearance_pts=lambda pts:np.ones(len(pts)))
        checker=S(dt=.05,kappa_max=2.,kappa_rate=5.,length=.37,width=.31,field=field)
        checker.clearances=lambda *a,**kw:ob.TrajectoryChecker.clearances(checker,*a,**kw)
        pose=(0.,0.,0.);obs=np.array([[.7,0.]])
        current=ob.solid_body_obstacle_distance(pose,.37,.31,obs)
        nominal=rn.rejoin_path_clear(checker,pose,(.08,0.),obs,horizon=5.)
        self.assertTrue(rn.rejoin_is_safe(*nominal,.1,.03,cur_obs_clear=current))
        self.assertFalse(rn.rejoin_future_is_safe(checker,pose,(.08,0.),obs,
            .3,0.,0.,2.,.1,.03,current))
        self.assertTrue(rn.rejoin_future_is_safe(checker,pose,(.65,.7),obs,
            .3,0.,0.,2.,.1,.03,current))
        n=S(n_path=3,rejoin_search_m=.5,planner=S(mean_ds=.1),nearest_idx=0,
            path_xy=np.array([[0.,0.],[.08,0.],[.65,.7]]),
            path_normals=np.zeros((3,2)),path_heading=np.zeros(3),
            body_len=.37,body_wid=.31,field=field,rejoin_margin=.03,kappa_max=2.,
            checker=checker,rejoin_obs_margin=.1,body_obs_clr=current,
            v_meas=0.,rejoin_speed=.3,kappa_prev=0.,rejoin_horizon=5.,
            recovery_dynamic=(),plan_age_now=0.)
        chosen=rn.RaceNodeReal.rejoin_pick_target(n,pose,0.,obs)
        self.assertIsNotNone(chosen)
        self.assertEqual(chosen[0],2)
        self.assertEqual(n.rejoin_rejects,1)
        self.assertFalse(rn.rejoin_future_is_safe(checker,pose,(.65,.7),obs,
            .3,0.,0.,2.,.1,.03,current,deadline=0.))

    def test_tf_delayed_scan_is_retried_and_keeps_acquisition_time(self):
        from builtin_interfaces.msg import Time
        msg = S(header=S(stamp=Time(sec=100)))
        n = S(started=True, estop=False, halted=False, finished=False,
              pending_scans=deque([(msg, 100., 100.)]), scan_stop_after=1.,
              scan_tf_wait_s=.3, scan_tf_missing=0,
              laser_pose_at=lambda _: None, process_scan=lambda *a: None)
        with patch.object(rn.time, 'time', return_value=100.1):
            rn.RaceNodeReal.process_pending_scan(n)
        self.assertEqual(len(n.pending_scans), 1)
        done = []
        n.laser_pose_at = lambda _: (1., 2., 0.)
        n.process_scan = lambda *a: done.append(a)
        with patch.object(rn.time, 'time', return_value=100.2):
            rn.RaceNodeReal.process_pending_scan(n)
        self.assertEqual(done[0][1], 100.)
        self.assertEqual(len(n.pending_scans), 0)

    def test_calibration_optional_and_required_missing(self):
        report = {'straight': {}, 'kappa': {}}
        missing = [{'name': '/odom/filtered', 'why': 'not installed'}]
        quick_calib.finish_verdict(report, missing, [])
        self.assertEqual(report['verdict'], 'OK')
        quick_calib.finish_verdict(report, [{'name': '/odom', 'why': 'missing'}], [])
        self.assertEqual(report['verdict'], 'INCOMPLETE')
        report = {'straight': {}, 'kappa': {}, 'resolved_inputs': ['/imu']}
        quick_calib.finish_verdict(report, [{'name': '/imu', 'why': 'alternate topic used'}], [])
        self.assertEqual(report['verdict'], 'OK')

    def test_full_control_cycle_uses_one_snapshot_even_during_swap(self):
        import rclpy
        from test_safety import FakePub
        cfg = yaml.safe_load((RACE.parent / 'config/default_PRO.yaml').read_text())
        cfg['topics']['cmd_vel'] = '/review_only/cmd_vel'
        cfg['race']['selfcheck']['require_limo_status']=False
        args = S(mode='q1', allow_reverse=False, no_avoid=False, sim=False,
                 gt_topic=None, yes=True, force=False, laps=0,
                 stall_timeout=0., duration=None)
        bundle = circle_path()
        bundle['meta'] = {'a_lat_max': 1.4}
        bundle['field'] = make_checker(bundle).field
        bundle['odom_topic'] = '/review_only/odom'
        # No executor is spun, and the command publisher is replaced before ticks.
        rclpy.init()
        n = rn.RaceNodeReal(S(sim=False, cfg=cfg), args, bundle)
        try:
            n.cmd_pub = FakePub()
            pose = [*bundle['path_xy'][0], float(bundle['path_heading'][0])]
            n.map_pose = lambda: (pose, 0.)
            n.started = n.initialized = True
            # Other callback ordering tests isolate the new raw-scan shield;
            # its TF/frame path is exercised separately below and by native ROS.
            n.raw_scan_guard=lambda *a:(True,'')
            n.last_odom_t = rn.time.time()
            n.start_time = n.lap_start = rn.time.time()
            n.start_idx = 0
            first = rn.build_snapshot(800, np.arange(800), np.zeros(800),
                                      np.full(800, .35), 1., {'action': 'none'},
                                      rn.time.time(), rn.time.time(), rn.time.time(), [],
                                      np.array([[7., 1.]]))
            second = rn.build_snapshot(800, np.arange(800), np.zeros(800),
                                       np.zeros(800), 1., {'action': 'none'},
                                       rn.time.time(), rn.time.time(), rn.time.time(), [],
                                       np.array([[8., 0.]]))
            n.plan = first
            def recovery(now, p, snapshot, scan_age):
                self.assertIs(snapshot, first)
                self.assertIs(n.rejoin_obs_pts, first.obs_pts)
                return False
            n.stuck_tick = recovery
            def rejoin(now, p, err, nominal_blocked=False, heading_error=0.):
                self.assertIs(n.rejoin_obs_pts, first.obs_pts)
                n.plan = second
                return None
            n.rejoin_tick = rejoin
            n.last_scan_t = rn.time.time()
            n.control_step()
            self.assertAlmostEqual(n.last_cmd[0], .35)
            n.stuck_tick = lambda *a: False
            n.args.debug_plans=True
            n.rejoin_tick = lambda *a: setattr(n,'plan',first)
            n.control_step()
            self.assertEqual(n.last_cmd, (0., 0.))
            captured=n.control_debug_queue.get_nowait()
            self.assertIs(captured['snapshot'],second)
            self.assertIs(n.plan,first)
            n.args.debug_plans=False
            n.rejoin_tick = lambda *a: None
            n.map_pose=lambda:(None,None)
            n.control_step()
            self.assertEqual(n.last_cmd,(0.,0.))
            self.assertIsNone(n.plan)
            held_epoch=n.planning_epoch
            n.control_step()
            self.assertEqual(n.planning_epoch,held_epoch)
            n.map_pose=lambda:(pose,0.)
            n.control_step()
            self.assertIn('no_plan',n.stop_reasons)
            n.plan=first
            n.control_step()
            self.assertGreater(n.last_cmd[0],0.)
            # Deliberate avoidance is not a corridor departure requiring rejoin.
            n.rejoin_tick = types.MethodType(rn.RaceNodeReal.rejoin_tick, n)
            n.rejoin_armed = True
            n.rejoin_state = 'off'
            n.plan = rn.build_snapshot(800, np.arange(800), np.full(800, .5),
                                       np.full(800, .35), 1., {'action': 'none'},
                                       rn.time.time(), rn.time.time(), rn.time.time(), [])
            avoiding_pose = [pose[0] + .5, pose[1], pose[2]]
            n.map_pose = lambda: (avoiding_pose, 0.)
            n.control_step()
            self.assertEqual(n.rejoin_state, 'off')
            self.assertGreater(n.last_cmd[0], 0.)
            n.map_pose = lambda: (pose, 0.)
            # Exercise the actual reversing branch through the whole timer callback.
            n.allow_reverse = True
            n.stuck_tick = types.MethodType(rn.RaceNodeReal.stuck_tick, n)
            n.stuck_state = 'reversing'
            n.stuck_from = (0., pose[0], pose[1])
            n.stuck_since = rn.time.time()
            n.reverse_target_m = .3
            n.stuck_kappa_cmd = 1.2
            n.plan = rn.build_snapshot(800, [], [], [], 1., {'action': 'none'},
                                       0., 0., 0., [])
            n.plan_age_now = .1
            n.control_step()
            self.assertEqual(n.last_cmd, (0., 0.))
            self.assertEqual(n.reverse_aborts, 1)
            n.plan = first
            n.stuck_tick = lambda *a: False
            n.rejoin_tick = lambda *a: None
            n.localization_cov = lambda: (.5,.5,.1)
            n.control_step()
            self.assertEqual(n.last_cmd, (0.,0.))
            self.assertIn('localization_untrusted',n.stop_reasons)
            self.assertIsNone(n.plan)
            self.assertIsNone(n.planning_input)
            n.localization_cov = lambda: (.01,.01,.01)
            n.control_step()
            self.assertEqual(n.last_cmd,(0.,0.))
            self.assertIn('no_plan',n.stop_reasons)
            self.assertIsNotNone(n.planning_input)
            n.plan=first
            n.control_step()
            self.assertAlmostEqual(n.last_cmd[0],.35)
            n.last_odom_t = 0.
            n.control_step()
            self.assertEqual(n.last_cmd,(0.,0.))
            self.assertIn('odom_stale',n.stop_reasons)
            n.last_odom_t = rn.time.time()
            n.v_meas = float('nan')
            n.control_step()
            self.assertEqual(n.last_cmd,(0.,0.))
            self.assertIn('odom_nonfinite',n.stop_reasons)
            n.v_meas = 0.
            n.plan=first
            n.control_step()
            self.assertGreater(n.last_cmd[0],0.)
            n.cfg['race']['selfcheck']['require_limo_status']=True
            for status,stamp,reason in [(None,None,'vehicle_status_missing'),
                    (S(motion_mode=0,error_code=0,battery_voltage=12.),rn.time.time(),'wrong_motion_mode'),
                    (S(motion_mode=1,error_code=1,battery_voltage=12.),rn.time.time(),'vehicle_error'),
                    (S(motion_mode=1,error_code=0,battery_voltage=float('nan')),rn.time.time(),'battery_untrusted'),
                    (S(motion_mode=1,error_code=0,battery_voltage=12.),0.,'vehicle_status_stale')]:
                n.status=status;n.last_status_t=stamp;n.vehicle_state=(status,stamp);n.control_step()
                self.assertEqual(n.last_cmd,(0.,0.));self.assertIn(reason,n.stop_reasons)
            n.on_status(S(motion_mode=1,error_code=0,battery_voltage=12.))
            n.plan=first
            n.control_step();self.assertGreater(n.last_cmd[0],0.)
            # A normal static plan also needs proof of the speed actually sent.
            # A producer cap alone is not that proof (it rolls out at measured v).
            with patch.object(n.checker,'clearances',return_value=(0.,.5)):
                n.control_step();self.assertEqual(n.last_cmd,(0.,0.))
                self.assertIn('static_actual_blocked',n.stop_reasons)
            def gap_at_actual_motion(trajectory,*a,**kw):
                distance=sum(math.hypot(b[1]-a[1],b[2]-a[2])
                             for a,b in zip(trajectory,trajectory[1:]))
                return (1. if distance<.46 else 0.,1.)
            with patch.object(n.checker,'clearances',side_effect=gap_at_actual_motion):
                n.control_step();self.assertAlmostEqual(n.last_cmd[0],.175)
            def nonmonotonic_gap(trajectory,*a,**kw):
                distance=sum(math.hypot(b[1]-a[1],b[2]-a[2])
                             for a,b in zip(trajectory,trajectory[1:]))
                return (1. if .45<distance<.6 else 0.,1.)
            with patch.object(n.checker,'clearances',side_effect=nonmonotonic_gap):
                n.control_step();self.assertAlmostEqual(n.last_cmd[0],.2625)
            def with_dynamic(objects):
                return rn.build_snapshot(800,np.arange(800),np.zeros(800),np.full(800,.35),1.,
                    {'action':'none'},rn.time.time(),rn.time.time(),rn.time.time(),[],
                    dynamic_obstacles=objects)
            n.plan=with_dynamic([(pose[0]+.05,pose[1],0.,0.,.2)])
            n.control_step();self.assertEqual(n.last_cmd,(0.,0.))
            self.assertIn('dynamic_actual_blocked',n.stop_reasons)
            n.plan=with_dynamic([(pose[0]+10.,pose[1]+10.,0.,0.,.2)])
            n.control_step();self.assertGreater(n.last_cmd[0],0.)
            # Raw-scan speed selection must precede the moving-object check:
            # its rollout uses the actual reduced output, not the old cap.
            raw_pairs=[]
            def raw_limit(v,k):
                raw_pairs.append((v,k))
                return v<=.2,'raw_obstacle'
            n.raw_scan_guard=raw_limit
            with patch.object(n.checker,'rollout_fast',wraps=n.checker.rollout_fast) as predicted:
                n.control_step()
                self.assertAlmostEqual(n.last_cmd[0],.175)
                self.assertTrue(any(abs(float(c.args[1])-.175)<1e-8
                                    for c in predicted.call_args_list))
                nominal_ref=max(min(float(n.path_speed[n.nearest_idx]),n.speed_max),n.v_min)
                self.assertTrue(all(abs(c.kwargs['lookahead_speed']-nominal_ref)<1e-8
                                    for c in predicted.call_args_list))
                expected_ld=max(n.ld_min,n.ld_base+n.ld_gain*nominal_ref)
                if n.ld_floor_enable:expected_ld=max(expected_ld,n.ld_floor)
                self.assertAlmostEqual(n.lookahead_now,expected_ld)
                self.assertAlmostEqual(raw_pairs[-1][1],n.last_cmd[1]/n.last_cmd[0])
            # Keep sim-v4's nominal preview policy after output reduction; a
            # measured speed above that reference still extends lookahead. Its
            # curvature still slews only once from the start-of-tick command.
            n.v_meas=1.2
            before_kappa=n.kappa_prev
            with patch.object(n.checker,'rollout_fast',wraps=n.checker.rollout_fast) as predicted:
                n.control_step()
                self.assertAlmostEqual(n.last_cmd[0],.175)
                self.assertTrue(all(abs(c.kwargs['lookahead_speed']-1.2)<1e-8
                                    for c in predicted.call_args_list))
                self.assertLessEqual(abs(n.kappa_prev-before_kappa),
                    n.kappa_rate*min(.2,max(.001,n.tick_dt))+1e-8)
            n.v_meas=0.
            n.raw_scan_guard=lambda *a:(False,'raw_obstacle')
            n.control_step();self.assertEqual(n.last_cmd,(0.,0.))
            self.assertIn('raw_obstacle',n.stop_reasons)
            n.raw_scan_guard=lambda *a:(True,'')
            old_rollout=n.checker.rollout_fast
            n.checker.rollout_fast=lambda *a,**kw:None
            n.control_step();self.assertEqual(n.last_cmd,(0.,0.))
            self.assertIn('dynamic_guard_timeout',n.stop_reasons)
            n.checker.rollout_fast=old_rollout
            n.control_step();self.assertGreater(n.last_cmd[0],0.)
            blocked_flags=[]
            n.rejoin_tick=lambda now,p,err,blocked=False,heading_error=0.: blocked_flags.append(blocked)
            def blocked_plan(stamp):
                return rn.build_snapshot(800,np.arange(800),np.zeros(800),np.zeros(800),1.,
                    {'action':'none'},stamp,stamp,stamp,[{'feasible':False}])
            n.plan=blocked_plan(rn.time.time())
            n.control_step();self.assertTrue(blocked_flags[-1])
            self.assertEqual(n.last_cmd,(0.,0.))
            n.plan=blocked_plan(0.)
            n.control_step();self.assertFalse(blocked_flags[-1])
            self.assertEqual(n.last_cmd,(0.,0.))
            n.plan=blocked_plan(rn.time.time());n.last_scan_t=0.
            n.control_step();self.assertFalse(blocked_flags[-1])
            self.assertEqual(n.last_cmd,(0.,0.))
            n.last_scan_t=rn.time.time()
            # Rejoin checks the actual final speed against static geometry too,
            # even without any moving-object hypotheses in the snapshot.
            n.plan=first
            n.rejoin_state='forward'
            n.rejoin_tick=lambda *a: {'idx':n.target_index(n.nearest_idx,.6),
                                      'reachable':True}
            with patch.object(n.checker,'clearances',return_value=(0.,.5)):
                n.control_step();self.assertEqual(n.last_cmd,(0.,0.))
                self.assertIn('rejoin_actual_blocked',n.stop_reasons)
            with patch.object(n.checker,'clearances',return_value=(1.,1.)):
                n.control_step();self.assertGreater(n.last_cmd[0],0.)
                self.assertLessEqual(n.last_cmd[0],n.rejoin_speed)
                with patch.object(rn,'target_trajectory',return_value=None):
                    n.control_step();self.assertEqual(n.last_cmd,(0.,0.))
                    self.assertIn('rejoin_guard_timeout',n.stop_reasons)
                n.control_step();self.assertGreater(n.last_cmd[0],0.)
            # Profile recovery uses the same route, no fixed-target trajectory,
            # no integral, and a full recovery horizon at the raw-selected speed.
            n.rejoin_tick=lambda *a: {'reachable':True,'profile':True}
            n.raw_scan_guard=lambda v,k:(v<=.2,'raw_obstacle')
            with patch.object(rn,'target_trajectory',side_effect=AssertionError('wrong controller')):
                with patch.object(n.checker,'rollout_fast',wraps=n.checker.rollout_fast) as predicted:
                    n.control_step()
                    self.assertGreater(n.last_cmd[0],0.)
                    self.assertLessEqual(n.last_cmd[0],.2)
                    self.assertTrue(all(not c.kwargs['integral_enabled']
                                        for c in predicted.call_args_list))
                    self.assertTrue(all(c.kwargs['horizon']==n.rejoin_horizon
                                        for c in predicted.call_args_list))
            with patch.object(n.checker,'clearances',return_value=(0.,.5)):
                n.control_step();self.assertEqual(n.last_cmd,(0.,0.))
                self.assertIn('rejoin_actual_blocked',n.stop_reasons)
            n.rejoin_tick=lambda *a: {'reachable':True,'profile':True,'speed':.1}
            with patch.object(n.checker,'clearances',return_value=(1.,1.)):
                n.control_step();self.assertAlmostEqual(n.last_cmd[0],.1)
        finally:
            n.kb.stop();n.kb.join(1.)
            n.destroy_node()
            rclpy.shutdown()

    def test_nonfinite_watchdogs_and_body_dimensions_refuse_before_node_creation(self):
        import copy
        cfg=yaml.safe_load((RACE.parent/'config/default_PRO.yaml').read_text())
        for dotted in ('race.tf.stop_after_s','race.obs2.plan_age.stop_after_s',
                       'race.obs2.plan_age.scan_stop_after_s','body.length_m','limits.a_long_max',
                       'race.obs2.rejoin.clear_heading_err_rad'):
            for value in (float('nan'),float('inf'),0.):
                bad=copy.deepcopy(cfg);parts=dotted.split('.');parent=bad
                for part in parts[:-1]:parent=parent[part]
                parent[parts[-1]]=value
                ok,why=rn.diaglib.validate_safety_keys(bad)
                self.assertFalse(ok)
                self.assertTrue(any(dotted in w for w in why))
        for value in (None,[],{'race':'wrong type'}):
            self.assertFalse(rn.diaglib.validate_safety_keys(value)[0])
        with tempfile.TemporaryDirectory() as d:
            cfg['race']['tf']['stop_after_s']=float('nan')
            file=Path(d,'bad.yaml');file.write_text(yaml.safe_dump(cfg))
            args=S(model='PRO',config=str(file),sim=False,yes=True,timeout=1.,logdir=d,force=False)
            with self.assertRaises(SystemExit):rn.diaglib.Session(args,'invalid watchdog',drives=True)

    def test_raw_scan_shield_uses_odom_motion_and_never_queries_tf_on_control(self):
        from geometry_msgs.msg import TransformStamped
        from sensor_msgs.msg import LaserScan
        transform=TransformStamped();transform.transform.rotation.w=1.
        msg=LaserScan();msg.header.frame_id='laser';msg.header.stamp.sec=99
        msg.header.stamp.nanosec=900000000
        msg.angle_min=0.;msg.angle_max=.2;msg.angle_increment=.1
        msg.range_min=.05;msg.range_max=8.;msg.ranges=[.176,float('inf'),float('inf')]
        n=S(scan=msg,scan_usable=True,scan_stop_after=1.,tf_stop=.5,
            raw_scan_snapshot=None,raw_odom_pose=(0.,0.,0.,100.,100.),
            raw_scan_pending=deque([(msg,99.9,100.)]),scan_tf_wait_s=.3,
            odom=S(twist=S(twist=S(linear=S(x=.2),angular=S(z=0.)))),
            lidar_from_tf=True,lidar_frame='laser',lidar_x=.124,lidar_y=0.,lidar_yaw=0.,
            body_len=.37,body_wid=.31,cfg={'limits':{'a_long_max':.6},
                'race':{'obs2':{'plan':{'obs_clear_floor_m':.06}}}},
            map_pose=lambda:(_ for _ in ()).throw(AssertionError('map TF must not be used')))
        def missing(*a):raise rn.LookupException('delayed odom TF')
        n.buf=S(lookup_transform=missing)
        with patch.object(rn.time,'time',return_value=100.):
            rn.RaceNodeReal.process_pending_raw_scan(n)
            self.assertEqual(len(n.raw_scan_pending),1)
            self.assertEqual(rn.RaceNodeReal.raw_scan_guard(n,.2,0.),(False,'raw_scan_pending'))
            n.buf.lookup_transform=lambda *a:transform
            rn.RaceNodeReal.process_pending_raw_scan(n)
            self.assertFalse(n.raw_scan_pending)
            self.assertEqual(rn.RaceNodeReal.raw_scan_guard(n,.2,0.),(False,'raw_obstacle'))
            old_snapshot=n.raw_scan_snapshot
            msg.ranges=[.25,float('inf'),float('inf')]
            self.assertNotEqual(old_snapshot[0][0][0],.374)
            self.assertTrue(rn.RaceNodeReal.cache_raw_scan(n,msg,99.9))
            def forbidden(*a):raise AssertionError('control TF lookup would surrender the GIL')
            n.buf.lookup_transform=forbidden
            self.assertTrue(rn.RaceNodeReal.raw_scan_guard(n,.2,0.)[0])
            n.raw_odom_pose=(.1,0.,0.,100.,100.)
            self.assertEqual(rn.RaceNodeReal.raw_scan_guard(n,.2,0.),(False,'raw_obstacle'))
            n.raw_odom_pose=(0.,0.,0.,100.,100.)
            full_cfg=n.cfg;n.cfg={}
            self.assertTrue(rn.RaceNodeReal.raw_scan_guard(n,.2,0.)[0])
            n.cfg=full_cfg;n.scan_usable=False
            self.assertEqual(rn.RaceNodeReal.raw_scan_guard(n,.2,0.),(False,'raw_scan_invalid'))
            n.scan_usable=True
        with patch.object(rn.time,'time',return_value=101.1):
            self.assertEqual(rn.RaceNodeReal.raw_scan_guard(n,.2,0.),(False,'raw_scan_stale'))

    def test_dynamic_stop_cannot_expire_into_unverified_creep(self):
        for verified in (False,True):
            v,reasons=rn.decide_speed(base_state(dyn_action='stop',dyn_cap=0.,
                dyn_verified=verified,dyn_held_s=100.,dyn_min_clear=9.9))
            self.assertEqual(v,0.)
            self.assertIn('dynamic_stop',reasons)

    def test_nonfinite_diagnostic_odometry_aborts_before_motion(self):
        import ackermann_test as at
        from nav_msgs.msg import Odometry
        from test_safety import FakePub
        rig=S(odom_count=0,odom_t=None,stopping=False,pub=FakePub(),
              get_clock=lambda:S(now=lambda:S(nanoseconds=100000000000)))
        msg=Odometry();msg.header.stamp.sec=100;msg.pose.pose.orientation.w=1.
        at.Rig._odom(rig,msg);self.assertIsNotNone(rig.odom_t)
        for field in ('pose','twist','quaternion'):
            msg=Odometry();msg.header.stamp.sec=100;msg.pose.pose.orientation.w=1.
            if field=='pose':msg.pose.pose.position.x=float('nan')
            elif field=='twist':msg.twist.twist.linear.x=float('inf')
            else:msg.pose.pose.orientation.w=0.
            at.Rig._odom(rig,msg)
            with self.assertRaises(at.Abort):at.Rig.publish(rig,.2,0.)
            self.assertEqual(rig.pub.sent[-1],(0.,0.))

    def test_zero_planner_budget_fails_closed_with_complete_metadata(self):
        path=circle_path()
        checker=make_checker(path)
        planner=ob.AvoidPlanner(checker.field,path,{'budget_ms':0.,'relax_budget_ms':0.},
                                {'length':.322,'width':.22})
        planner.attach_checker(checker)
        pose=(*path['path_xy'][0],float(path['path_heading'][0]))
        idxs,off,cap,info=planner.plan(0,100,5,path['path_xy'][20:25],np.zeros(800),.8,
                                     pose=pose,v=.3,prev_cap=np.full(800,.8))
        self.assertTrue(info)
        self.assertFalse(info[0]['feasible'])
        self.assertTrue(np.all(cap==0.))
        self.assertIn('obs_clear',info[0])
        self.assertIn('wall_clear',info[0])

    def test_usable_scan_accepts_clear_returns_but_not_a_blind_sensor(self):
        from sensor_msgs.msg import LaserScan
        msg=LaserScan();msg.angle_min=-1.;msg.angle_max=1.;msg.angle_increment=.02
        msg.range_min=.1;msg.range_max=8.;msg.ranges=[float('inf')]*101
        self.assertTrue(rn.scan_is_usable(msg))
        for value in (float('nan'),float('-inf'),0.,-.1):
            msg.ranges=[value]*101
            self.assertFalse(rn.scan_is_usable(msg))
        msg.ranges=[2.]*101;msg.angle_increment=0.
        self.assertFalse(rn.scan_is_usable(msg))

    def test_simulator_envelope_covers_steered_wheels_not_only_the_body(self):
        import xml.etree.ElementTree as ET
        root=ET.parse(RACE.parents[1]/'src/limo_ros2/limo_car/gazebo/ackermann.xacro').getroot()
        values={p.get('name'):float(p.get('value')) for p in root
                if p.tag.endswith('property') and p.get('name') in
                ('base_x_size','base_y_size','wheelbase','track','wheel_radius','wheel_length')}
        fore=values['wheelbase']+2*math.hypot(values['wheel_radius'],values['wheel_length'])
        side=max(values['base_y_size'],values['track']+2*math.hypot(values['wheel_radius'],values['wheel_length']))
        for file in ('default_PRO.yaml','default_LIMO1.yaml','first_drive_PRO.yaml'):
            cfg=yaml.safe_load((RACE.parent/'config'/file).read_text())
            self.assertGreaterEqual(cfg['body']['sim_length_m'],fore)
            self.assertGreaterEqual(cfg['body']['sim_width_m'],side)
            ok,why=rn.diaglib.validate_safety_keys(cfg)
            self.assertTrue(ok,why)
        cfg=yaml.safe_load((RACE.parent/'config/first_drive_PRO.yaml').read_text())
        self.assertTrue(all(m['speed_max']<=.2 and not m.get('allow_reverse',False)
                            for m in cfg['race']['modes'].values()))

    def test_process_scan_keeps_one_input_state_and_accepts_committed_metadata(self):
        import rclpy
        from sensor_msgs.msg import LaserScan
        cfg=yaml.safe_load((RACE.parent/'config/default_PRO.yaml').read_text())
        args=S(mode='q1',allow_reverse=False,no_avoid=False,sim=False,gt_topic=None,
               yes=True,force=False,laps=0,stall_timeout=0.,duration=None)
        path=circle_path();path['meta']={'a_lat_max':1.4};path['field']=make_checker(path).field
        path['odom_topic']='/review_only/odom'
        rclpy.init()
        n=rn.RaceNodeReal(S(sim=False,cfg=cfg),args,path)
        try:
            t=rn.time.time();pose=(*path['path_xy'][0],float(path['path_heading'][0]))
            n.planning_input=(pose,t,0,.3,.2,.01,n.planning_epoch)
            n.pose_t=t;n.pose=pose
            n.localization_cov=lambda:None
            def tracker(*a):
                n.planning_input=((99.,99.,99.),t,99,9.,9.,9.,n.planning_epoch)
                n.nearest_idx=99;n.v_meas=9.;n.kappa_prev=9.;n.lat_i=9.
            n.tracker.step=tracker
            tr=ob.Track(dict(centre=np.array([5.,1.]),lo=np.array([4.9,.9]),
                             hi=np.array([5.1,1.1]),n=10),t,{})
            tr.confirmed=True;tr.static=False;tr.x[3]=.2
            n.tracker.tracks=[tr]
            requests=[]
            def assess(factory,speed,*a,**kw):
                requests.append(speed)
                return dict(action='none',min_clear=float('inf'),speed_cap=None,
                            track_id=None,kind=None,conflict=False,motion_verified=True)
            n.dynguard.assess_motion=assess
            info=[dict(idx_a=0,idx_b=99,side='committed',offset=.2,obs_clear=.1,
                       wall_clear=.2,feasible=True,rollout=True,held=True,relax_stage=2,
                       need_obs=.06,need_wall=.02,speed_cap=.2)]
            captured=[]
            def plan(*a,**kw):
                captured.append((a,kw))
                return np.arange(100),np.full(100,.2),np.full(100,.2),info
            n.planner.plan=plan
            msg=LaserScan();msg.range_min=.1;msg.range_max=8.;msg.ranges=[float('inf')]*101
            n.process_scan(msg,t,(0.,0.,0.))
            a,kw=captured[0]
            self.assertEqual(a[0],0)
            self.assertEqual(kw['pose'],pose)
            self.assertEqual(kw['kappa0'],.2)
            self.assertEqual(kw['initial_lat_i'],.01)
            self.assertEqual(kw['v'],.3)
            self.assertEqual(requests,[.2])
            self.assertAlmostEqual(n.plan.cap[0],.2)
            self.assertAlmostEqual(n.plan.offset[0],.2)
            # Stop while the planner is in flight. Its otherwise fresh result
            # cannot resurrect the invalidated plan; a new epoch can publish.
            def old_plan(*a,**kw):
                result=plan(*a,**kw)
                n.invalidate_plan()
                return result
            n.planner.plan=old_plan
            n.planning_input=(pose,t,0,.3,.2,.01,n.planning_epoch)
            n.process_scan(msg,t,(0.,0.,0.))
            self.assertIsNone(n.plan)
            n.planner.plan=plan
            n.planning_input=(pose,t,0,.3,.2,.01,n.planning_epoch)
            n.process_scan(msg,t,(0.,0.,0.))
            self.assertIsNotNone(n.plan)
        finally:
            n.kb.stop();n.kb.join(1.)
            n.destroy_node();rclpy.shutdown()

    def test_path_loader_requires_version_verdict_and_both_hashes(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            rl.save_pgm(root / 'map.pgm', np.full((20, 20), 254))
            (root / 'map.yaml').write_text(yaml.safe_dump({
                'image': 'map.pgm', 'resolution': .5, 'origin': [-5., -5., 0.]}))
            data = circle_path(n=20, r=1.)
            meta = rl.path_meta(str(root / 'map.yaml'), str(root / 'map.pgm'),
                                {'verdict': 'PASS','body_length_m':.322,'body_width_m':.22})
            args = S(map_name='unused', path_npz=str(root / 'path.npz'),
                     map_yaml=str(root / 'map.yaml'), sim=False, force=False)
            session = S(cfg={},sim=False)
            for remove in ('geometry_version', 'map_sha256', 'map_yaml_sha256', 'verdict','body_length_m','body_width_m'):
                bad = dict(meta)
                del bad[remove]
                rl.save_global_path(data, bad, args.path_npz)
                with self.assertRaises(SystemExit):
                    rn.load_bundle(session, args)
            rl.save_global_path(data, meta, args.path_npz)
            self.assertIsNotNone(rn.load_bundle(session, args))

    def test_docker_reuse_checks_image_id_mount_and_transport(self):
        repo = RACE.parents[1]
        with tempfile.TemporaryDirectory() as d:
            fake = Path(d) / 'docker'
            fake.write_text("""#!/usr/bin/env python3
import os, sys
a = sys.argv[1:]
if a[0] == 'ps': print('limo_race')
elif a[0] == 'inspect':
    f = a[2]
    if f == '{{.Image}}': print('sha256:old')
    elif f == '{{.Config.Image}}': print(os.getenv('TEST_IMAGE_NAME','wj7777/limo_race:latest'))
    elif '.Config.Env' in f:
        print('LIMO_MODEL=PRO\\nROS_DOMAIN_ID=0\\nRMW_IMPLEMENTATION=' + os.getenv('TEST_RMW', 'rmw_fastrtps_cpp') + '\\nROS_LOCALHOST_ONLY=0')
    else: print(os.getenv('TEST_MOUNT', '/tmp/review-workspace'))
elif a[:2] == ['image', 'inspect']: print(os.getenv('TEST_IMAGE', 'sha256:old'))
elif a[0] == 'exec': print('EXECUTED')
else: raise SystemExit('unexpected Docker operation')
""")
            fake.chmod(0o755)
            env = dict(os.environ, PATH=d + ':' + os.environ['PATH'],
                       WORKDIR_HOST='/tmp/review-workspace', IMAGE='wj7777/limo_race:latest',
                       NAME='limo_race', ROS_DOMAIN_ID='0', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                       ROS_LOCALHOST_ONLY='0')
            for changes, want in (({}, 0), ({'TEST_IMAGE_NAME':'another:alias'},0), ({'TEST_IMAGE': 'sha256:new'}, 3),
                                  ({'TEST_MOUNT': ''}, 3),
                                  ({'TEST_RMW': 'rmw_cyclonedds_cpp'}, 3)):
                result = subprocess.run(['bash', str(repo / 'docker/run_robot.sh'), '--model', 'PRO'],
                                        env=dict(env, **changes), capture_output=True,
                                        text=True, timeout=5)
                self.assertEqual(result.returncode, want, result.stdout + result.stderr)

    def test_reverse_gate_can_fire_without_rejoin_handover(self):
        n = S(stuck_enable=True, allow_reverse=True, stuck_state='idle',
              pose_hist=[(96., 0., 0.)], stuck_trigger=3., force_stuck=False,
              plan_age_now=.1, plan_stop_after=1.5, scan_stop_after=1.,
              stuck_eps=.08, v_meas=0., motion_speed_eps=.03,
              forward_blocked_since=98., reverse_used_m=0., reverse_budget_m=.6,
              stuck_attempts=0, stuck_max=3, rear_clearance=lambda _: 1.,
              stuck_rear_min=.35, forward_escape_clear=lambda *a: 0.,
              rejoin_obs_pts=np.empty((0, 2)), escape_margin_m=.02,
              stop_run_start=97., path_progress_m=0., rejoin_block_s=1.5, reverse_standstill_s=2.5,
              reverse_stop_dist_m=.1, reverse_step_cap_m=.3,
              rear_swept_clear=lambda *a: 1., motion_hist=[],
              obstacle_side=lambda _: .4, stuck_rev_k=1.2, stuck_rev_v=.15,
              log=lambda _: None, run_time=lambda: 0., stuck_events=[], reverse_events=[],
              obs_clear_now=1., halt=lambda: None)
        self.assertTrue(rn.RaceNodeReal.stuck_tick(n, 100., [0., 0., 0.], snap(), .1))
        self.assertEqual(n.stuck_state, 'reversing')
        self.assertEqual(n.stuck_attempts, 1)

    def test_missing_odometry_aborts_calibration_before_any_motion(self):
        with tempfile.TemporaryDirectory() as d:
            class Rig:
                def __init__(self, session): self.session = session
                def spin(self, _): pass
                def wait_for(self, *a):
                    self.session.note_missing('/odom')
                    return False
                def halt(self, _): pass
                def destroy_node(self): pass
            with patch.object(sys, 'argv', ['quick_calib', '--model', 'PRO', '--yes', '--logdir', d]), \
                 patch.object(quick_calib.at, 'Rig', Rig), \
                 patch.object(quick_calib.at.Tester, 'drive', side_effect=AssertionError('motion requested')), \
                 patch.object(quick_calib.rclpy, 'init'), \
                 patch.object(quick_calib.rclpy, 'ok', return_value=False):
                self.assertEqual(quick_calib.main(), 2)
            import json
            report = json.loads((Path(d) / 'quick_calib.json').read_text())
            self.assertEqual(report['verdict'], 'INCOMPLETE')
            self.assertIn('no odometry', report['aborted'])

    def test_default_real_model_configs_start_and_sim_requires_sim_flag(self):
        with tempfile.TemporaryDirectory() as d:
            for model in ('PRO', 'LIMO1'):
                args = S(model=model, config=None, sim=False, yes=True,
                         timeout=1., logdir=d, force=False)
                session = quick_calib.diaglib.Session(args, 'review validation', drives=True)
                self.assertEqual(session.model, model)
            args.model = 'SIM'
            with self.assertRaises(SystemExit):
                quick_calib.diaglib.Session(args, 'review validation', drives=True)

    def test_simulator_process_inventory_includes_dynamic_movers(self):
        with tempfile.TemporaryDirectory() as d:
            fake = Path(d) / 'docker'
            fake.write_text('#!/bin/sh\nprintf "314 python3 real/race/sim_worlds/dynamic_obstacle.py --pattern cross\\n"\n')
            fake.chmod(0o755)
            result = subprocess.run(['bash', str(RACE / 'tools/simctl.sh'), 'check'],
                                    env=dict(os.environ, PATH=d + ':' + os.environ['PATH']),
                                    capture_output=True, text=True, timeout=5)
            self.assertEqual(result.returncode, 0)
            self.assertIn('running: 314', result.stdout)

    def test_cli_rejects_race_reverse_before_node_initialization(self):
        result = subprocess.run([sys.executable, str(RACE / 'race_node_real.py'),
                                 '--mode', 'race', '--allow-reverse'],
                                capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 2)
        self.assertIn('only supported', result.stderr)
        self.assertNotIn('Traceback', result.stderr)


if __name__ == '__main__':
    unittest.main()
