#!/usr/bin/env python3
"""Replay a captured planner input without ROS/Gazebo."""
import argparse
import json
import os
import sys
import time
import numpy as np
sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import obstacles as ob
import racelib as rl
import frenet_planner as fp


def main():
    p=argparse.ArgumentParser()
    p.add_argument('scene')
    p.add_argument('--budget-ms',type=float)
    p.add_argument('--static-only',action='store_true')
    p.add_argument('--planner',choices=['offset','frenet'],default=None)
    p.add_argument('--repeat',type=int,default=1)
    a=p.parse_args()
    d=np.load(a.scene)
    cfg=json.loads(str(d['cfg']))
    body=cfg['body']
    path={k:d[k] for k in ('path_xy','path_normals','path_heading','path_ds','path_kappa','left_b','right_b')}
    field=rl.WallField(d['field_free'],float(d['resolution']),d['origin'])
    plan_cfg=dict(cfg['race']['obs2']['plan'])
    if a.budget_ms is not None:
        plan_cfg.update(budget_ms=a.budget_ms,relax_budget_ms=a.budget_ms)
    shape={'length':body['sim_length_m'],'width':body['sim_width_m']}
    kind=a.planner or cfg['race']['obs2'].get('planner','offset')
    if kind=='frenet':
        fcfg=dict(cfg['race']['obs2'].get('frenet',{}))
        fcfg.setdefault('kappa_max',cfg['race']['control'].get('kappa_max',2.0))
        fcfg.setdefault('a_lat_max',cfg['limits'].get('a_lat_max',1.4))
        fcfg.setdefault('a_long_max',cfg['limits'].get('a_long_max',0.6))
        if a.budget_ms is not None:
            fcfg['budget_ms']=a.budget_ms
        planner=fp.FrenetPlanner(field,path,fcfg,shape,plan_cfg=plan_cfg)
    else:
        planner=ob.AvoidPlanner(field,path,plan_cfg,shape)
    ctl=dict(cfg['race']['control'])
    ctl['lookahead_min']=ctl['lookahead_min_m']
    ctl['avoid_control']=cfg['race']['obs2']['avoid_control']
    checker=ob.TrajectoryChecker(path,field,ctl,shape,cfg['race']['obs2']['rollout'])
    planner.attach_checker(checker)
    tracks=json.loads(str(d['tracks'])) if 'tracks' in d else []
    dyn=[(t['x'],t['y'],t['vx'],t['vy'],max(.5*(t['size'][0]**2+t['size'][1]**2)**.5,.1))
         for t in tracks if t.get('confirmed') and (not t.get('static') or t.get('motion_hint'))]
    times=[]
    for _ in range(max(1,a.repeat)):
        started=time.perf_counter()
        result=planner.plan(int(d['start_idx']),int(d['n_ahead']),5,
                            d['obs'] if a.static_only else d['plan_obs'],d['prev_offset'],
                            float(d['speed_max']),pose=d['pose'],v=float(d['v']),kappa0=float(d['kappa0']),
                            prev_cap=d['prev_cap'] if 'prev_cap' in d else None,
                            static_obs=d['obs'],dynamic_obstacles=dyn,
                            initial_lat_i=float(d['initial_lat_i']) if 'initial_lat_i' in d else 0.)
        times.append(1000*(time.perf_counter()-started))
    idxs,off,cap,info=result
    print(json.dumps(dict(planner=kind,ms=times[-1],ms_max=max(times),info=info,stats=planner.relax_stats,
                          offset_max=float(np.abs(off).max()),cap_at_car=float(cap[5]),
                          offsets=[round(float(o),3) for o in off[::4]])))

if __name__=='__main__':main()
