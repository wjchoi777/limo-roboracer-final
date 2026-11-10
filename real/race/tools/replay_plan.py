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


def main():
    p=argparse.ArgumentParser()
    p.add_argument('scene')
    p.add_argument('--budget-ms',type=float)
    p.add_argument('--static-only',action='store_true')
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
    planner=ob.AvoidPlanner(field,path,plan_cfg,shape)
    ctl=dict(cfg['race']['control'])
    ctl['lookahead_min']=ctl['lookahead_min_m']
    ctl['avoid_control']=cfg['race']['obs2']['avoid_control']
    checker=ob.TrajectoryChecker(path,field,ctl,shape,cfg['race']['obs2']['rollout'])
    planner.attach_checker(checker)
    started=time.perf_counter()
    result=planner.plan(int(d['start_idx']),int(d['n_ahead']),5,
                        d['obs'] if a.static_only else d['plan_obs'],d['prev_offset'],
                        float(d['speed_max']),pose=d['pose'],v=float(d['v']),kappa0=float(d['kappa0']),
                        prev_cap=d['prev_cap'] if 'prev_cap' in d else None,
                        initial_lat_i=float(d['initial_lat_i']) if 'initial_lat_i' in d else 0.)
    print(json.dumps(dict(ms=1000*(time.perf_counter()-started),info=result[3],stats=planner.relax_stats)))

if __name__=='__main__':main()
