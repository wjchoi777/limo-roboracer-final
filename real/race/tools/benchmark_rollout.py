#!/usr/bin/env python3
"""Pure off-hardware PP guard benchmark under a competing planner-like thread."""
import argparse
import json
import math
from pathlib import Path
import statistics
import sys
import threading
import time
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import obstacles as ob


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--samples',type=int,default=40)
    p.add_argument('--out')
    args=p.parse_args()
    angles=np.linspace(0.,2*math.pi,800,endpoint=False)
    path=dict(path_xy=np.column_stack((5*np.cos(angles),5*np.sin(angles))),
              path_normals=np.column_stack((-np.cos(angles),-np.sin(angles))),
              path_heading=angles+math.pi/2,path_ds=np.full(800,10*math.pi/800))
    checker=ob.TrajectoryChecker(path,None,{},dict(length=.37,width=.31),{})
    pose=(*path['path_xy'][400],float(path['path_heading'][400]));offset=np.full(800,.3)
    stop=threading.Event()
    def contender():
        while not stop.is_set():
            value=0
            for i in range(4000):value+=i*i
            np.linalg.inv(np.eye(4)*3.)
    thread=threading.Thread(target=contender);thread.start()
    timings={m:[] for m in ('rollout','rollout_fast')}
    complete={m:0 for m in timings}
    try:
        for i in range(args.samples):
            for method in timings:
                start=time.perf_counter()
                trajectory=getattr(checker,method)(pose,.5,0.,offset,start_idx=400,horizon=2.,
                    avoiding=True,lookahead_speed=.5,deadline=time.monotonic()+.012)
                timings[method].append(1000*(time.perf_counter()-start))
                complete[method]+=trajectory is not None
    finally:
        stop.set();thread.join()
    result={m:dict(samples=len(t),median_ms=statistics.median(t),max_ms=max(t),
                   completed_inside_rollout_budget=complete[m]) for m,t in timings.items()}
    print(json.dumps(result,indent=2))
    if args.out:Path(args.out).write_text(json.dumps(result,indent=2))


if __name__=='__main__':main()
