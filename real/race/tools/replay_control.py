#!/usr/bin/env python3
"""Replay a control_debug snapshot without creating a ROS node or simulator."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace as S

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import obstacles as ob
import racelib as rl
import race_node_real as rn


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('snapshot')
    ap.add_argument('--horizon',type=float)
    args=ap.parse_args()
    with np.load(args.snapshot) as d:
        cfg=json.loads(str(d['cfg']))
        path={k:d[k] for k in ('path_xy','path_normals','path_heading','path_ds',
                              'path_kappa','left_b','right_b')}
        field=rl.WallField(d['field_free'],float(d['resolution']),d['origin'])
        ctl=dict(cfg['race']['control']);ctl['lookahead_min']=ctl['lookahead_min_m']
        ctl['avoid_control']=cfg['race']['obs2']['avoid_control']
        shape=dict(length=float(d['body_length']),width=float(d['body_width']))
        checker=ob.TrajectoryChecker(path,field,ctl,shape,cfg['race']['obs2']['rollout'])
        r=cfg['race']['obs2']['rejoin'];dynamic=cfg['race']['obs2']['dynamic']
        horizon=args.horizon if args.horizon is not None else r['rollout_horizon_s']
        pose=d['pose'];obs=d['obs_pts'];off=d['offset'];idx=int(d['start_idx'])
        moving=d['dynamic_objects'];age=float(d['dynamic_age']);v=float(d['v'])
        kappa=float(d['kappa0'])
        dyn=json.loads(str(d['dyn'])) if 'dyn' in d else {'action':'none'}
        avoiding=bool(np.any(np.abs(off)>.02)) or dyn.get('action','none')!='none'
        current=ob.solid_body_obstacle_distance(pose,shape['length'],shape['width'],obs)
        node=S(n_path=len(off),nearest_idx=idx,rejoin_search_m=r['search_ahead_m'],
            planner=S(mean_ds=float(path['path_ds'].mean())),checker=checker,field=field,
            path_xy=path['path_xy'],path_heading=path['path_heading'],path_normals=path['path_normals'],
            body_len=shape['length'],body_wid=shape['width'],kappa_max=ctl['kappa_max'],
            rejoin_speed=r['speed_mps'],v_meas=v,kappa_prev=kappa,rejoin_horizon=horizon,
            rejoin_margin=r['footprint_clear_m'],rejoin_obs_margin=r['obstacle_clear_m'],
            body_obs_clr=current,recovery_dynamic=moving,recovery_dynamic_age=age,
            plan_age_now=age,cfg=cfg,dynguard=S(horizon_s=dynamic['horizon_s'],clear_min=dynamic['clear_min_m']))
        start=time.perf_counter();target=rn.RaceNodeReal.rejoin_pick_target(node,pose,0.,obs,off)
        elapsed=1000*(time.perf_counter()-start)
        # Re-evaluate the bounded route-speed candidates offline. Runtime also
        # requires fresh input/raw/final guards; these results cannot arm it.
        # Use zero integral to match the recovery controller.
        slow_ctl=dict(ctl);slow_ctl['lat_i_gain']=0.
        slow_ctl['avoid_control']=dict(ctl['avoid_control'],lat_i_gain=0.)
        slow=ob.TrajectoryChecker(path,field,slow_ctl,shape,cfg['race']['obs2']['rollout'])
        alternatives=[]
        speeds=sorted({min(r['speed_mps'],max(ctl.get('v_min',.1),r['speed_mps']*f))
                       for f in (1.,.75,.5,.25)},reverse=True)
        for speed in speeds:
            trajectories=[slow.rollout_fast(pose,speed,kappa,off,horizon=horizon,
                start_idx=idx,initial_lat_i=0.,lookahead_speed=max(speed,abs(v)),avoiding=avoiding),
                slow.rollout_fast(pose,abs(v),kappa,off,horizon=horizon,start_idx=idx,
                    initial_lat_i=0.,v_target=speed,accel=cfg['limits']['a_long_max'],
                    lookahead_speed=max(speed,abs(v)),avoiding=avoiding)]
            gaps=[slow.clearances(t,obs,stride=1,dynamic_obstacles=moving,age=age)
                  for t in trajectories]
            end=trajectories[0][-1];end_idx=idx
            for _,x,y,_ in trajectories[0]:end_idx=slow.nearest(x,y,end_idx)
            error=float(np.dot(np.asarray(end[1:3])-path['path_xy'][end_idx],
                               path['path_normals'][end_idx])-off[end_idx])
            alternatives.append(dict(speed=speed,gaps=gaps,end_lateral_error=error,
                end_heading_error=rl.wrap(end[3]-path['path_heading'][end_idx]),
                current_profile_validator=rn.profile_rejoin_is_safe(checker,pose,off,idx,
                    speed,v,kappa,horizon,obs,r['obstacle_clear_m'],r['footprint_clear_m'],
                    current,dynamic_obstacles=moving,dynamic_margin=dynamic['clear_min_m'],
                    age=age,accel=cfg['limits']['a_long_max'],avoiding=avoiding)))
        print(json.dumps(dict(snapshot=str(Path(args.snapshot).resolve()),
            reason=str(d['stop_reasons']),pose=pose.tolist(),idx=idx,measured_v=v,
            target=target,target_search_ms=elapsed,rejected=node.rejoin_rejects,
            profile_alternatives=alternatives,runtime_recovery_speed=r['speed_mps'],
            recorded_command_candidates=(json.loads(str(d['command_candidates']))
                                           if 'command_candidates' in d else None),
            replay_source_sha256={Path(m.__file__).name:hashlib.sha256(Path(m.__file__).read_bytes()).hexdigest()
                                  for m in (rn,ob,rl)},
            snapshot_sha256=hashlib.sha256(Path(args.snapshot).read_bytes()).hexdigest(),
            scope='Offline current-code replay of captured input. Route recovery is integrated as a fallback; actual motion additionally requires fresh inputs and raw/final command guards. Not driving qualification.'),indent=2))


if __name__=='__main__':main()
