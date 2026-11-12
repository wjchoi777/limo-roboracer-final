#!/usr/bin/env python3
"""Explain one raw_debug_*.npz without ROS or Gazebo."""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import obstacles as ob


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('snapshot')
    args=ap.parse_args()
    with np.load(args.snapshot) as data:
        points=data['points'].reshape(-1,2)
        speed=max(float(data['speed']),abs(float(data['measured_speed'])))
        length,width=float(data['body_length']),float(data['body_width'])
        decel,reaction,margin=(float(data[k]) for k in ('decel','reaction_s','margin'))
        curvatures=tuple(dict.fromkeys((0.,float(data['kappa']),float(data['actual_kappa']))))
        reason=str(data['reason'])
        ages={k:float(data[k]) for k in ('scan_age','tf_age')}
    distance=speed*reaction+speed*speed/(2.*decel)
    def gap(px,py,x=0.,y=0.,yaw=0.):
        c,s=math.cos(yaw),math.sin(yaw);dx,dy=px-x,py-y
        return math.hypot(max(abs(c*dx+s*dy)-length/2.,0.),
                          max(abs(-s*dx+c*dy)-width/2.,0.))
    nearest=sorted((dict(point=p.tolist(),gap=gap(*p)) for p in points),
                   key=lambda p:p['gap'])[:8]
    results=[]
    for curvature in curvatures:
        safe=ob.braking_sweep_is_safe(points,speed,curvature,length,width,decel,
                                       reaction_s=reaction,margin=margin)
        first=None
        steps=max(1,int(math.ceil(distance/.02)))
        for i in range(steps+1):
            d=distance*i/steps;turn=d*curvature
            x,y=(d,0.) if abs(curvature)<1e-9 else (
                math.sin(turn)/curvature,(1.-math.cos(turn))/curvature)
            for p in points:
                initial=gap(*p);need=min(margin,initial);actual=gap(*p,x,y,turn)
                if initial<=0. or actual<need-1e-8:
                    first=dict(distance=d,point=p.tolist(),initial_gap=initial,
                               required_gap=need,predicted_gap=actual)
                    break
            if first is not None:break
        results.append(dict(curvature=curvature,safe=safe,first_violation=first))
    print(json.dumps(dict(snapshot=str(Path(args.snapshot).resolve()),reason=reason,
        speed=speed,braking_distance=distance,ages=ages,nearest_returns=nearest,
        checks=results,scope='Geometric replay; no wall-clock deadline or physical qualification'),
        indent=2))


if __name__=='__main__':main()
