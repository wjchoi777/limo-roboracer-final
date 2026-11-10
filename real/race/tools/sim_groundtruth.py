#!/usr/bin/env python3
"""Simulator-only solid-body/contact recorder, independent of localization."""
import argparse
from collections import deque
import csv
import json
import math
import os
from pathlib import Path
import signal
import re
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET
import numpy as np
import yaml

RACE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RACE)
import racelib as rl
from collision import rectangle_distance


def contact_pairs(line, car, obstacles):
    names=re.findall(r'collision[12]: "([^"]+)"',line)
    if len(names)%2:
        raise ValueError('incomplete contact collision pair')
    return [(a,b) for a,b in zip(names[::2],names[1::2])
            if ((a.startswith(car+'::') and b.split('::')[0] in obstacles)
                or (b.startswith(car+'::') and a.split('::')[0] in obstacles))]


def measured_laps(samples, path_npz):
    """Project actual world poses onto the fixed circuit, never AMCL poses."""
    path,meta=rl.load_global_path(path_npz)
    start_file=Path(meta['map_yaml']).parent/'start_pose.yaml'
    start=yaml.safe_load(start_file.read_text())['mapping_start']
    transform=rl.se2_compose(start['map'],rl.se2_inverse(start['odom']))
    xy=path['path_xy'];n=len(xy)
    length=float(path['path_ds'].sum());mean=length/n
    progress=0;idx=None;previous=None
    for row in samples:
        w,x,y,yaw=row[:4]
        if previous is not None:
            pw,px,py=previous
            if math.hypot(x-px,y-py)>.25+3.*(w-pw):
                raise ValueError('ground-truth robot teleported')
        mx,my,_=rl.se2_compose(transform,(x,y,yaw))
        if idx is None:
            idx=int(np.argmin(((xy-[mx,my])**2).sum(axis=1)))
        else:
            window=(idx+np.arange(-10,31))%n
            near=int(window[np.argmin(((xy[window]-[mx,my])**2).sum(axis=1))])
            delta=(near-idx)%n
            if delta>n//2:delta-=n
            progress+=delta;idx=near
        previous=(w,x,y)
    # Finishing is a vehicle crossing, not a point robot crossing. Report the
    # exact progress too; this allowance is bounded by front extent + one cell.
    allowance=min(.25,float(meta['body_length_m'])/2.+.05)
    return dict(progress_laps=progress/n,finish_allowance_m=allowance,
                completed=max(0,int(math.floor((progress*mean+allowance)/length))))


class PhysicsContacts:
    """All Gazebo physics contact pairs, including every wheel collision.

    gz is already supplied by Gazebo. No extra Python bindings or robot sensor
    plugin is used. A missing, lagged or dropped stream cannot certify a pass.
    """
    def __init__(self,node,args,obstacles):
        world=ET.parse(args.world).getroot().find('.//world')
        if world is None:raise ValueError('world element missing')
        topic='/gazebo/'+world.get('name')+'/physics/contacts'
        step=float(world.findtext('physics/max_step_size','0.001'))
        self.ready=threading.Event();self.node=node;self.args=args;self.obstacles=obstacles
        self.error=None
        Path(args.outdir,'contact_geometry.json').write_text(json.dumps(dict(
            physics_step_s=step,all_robot_links=True,body_box_length_m=args.body_length,
            body_box_width_m=args.body_width,topic=topic)))
        self.file=open(os.path.join(args.outdir,'physics_contacts.csv'),'w',newline='')
        self.writer=csv.DictWriter(self.file,fieldnames=['wall_t','sim_t','lag_s','pairs'])
        self.writer.writeheader()
        self.stderr=open(os.path.join(args.outdir,'physics_contacts.log'),'w')
        self.proc=subprocess.Popen(['stdbuf','-oL','gz','topic','-e',topic,'-u'],
                                   stdout=subprocess.PIPE,stderr=self.stderr,text=True,bufsize=1)
        self.thread=threading.Thread(target=self.read,daemon=True);self.thread.start()

    def read(self):
        try:
            for line in self.proc.stdout:
                stamps=re.findall(r'time \{ sec: (\d+)(?: nsec: (\d+))? \}',line)
                if not stamps:continue
                sec,ns=stamps[-1];stamp=int(sec)+int(ns or 0)*1e-9
                pairs=contact_pairs(line,self.args.car,self.obstacles)
                now=self.node.get_clock().now().nanoseconds*1e-9
                self.writer.writerow(dict(wall_t=time.time(),sim_t=stamp,lag_s=now-stamp,
                                          pairs=json.dumps(pairs)))
                self.ready.set()
        except Exception as exc:
            self.error=str(exc)
        finally:
            self.file.flush()

    def close(self):
        if self.proc.poll() is None:self.proc.terminate()
        try:self.proc.wait(timeout=2.)
        except subprocess.TimeoutExpired:self.proc.kill();self.proc.wait()
        self.thread.join(2.)
        self.file.close();self.stderr.close();self.proc.stdout.close()
        if self.error:print('physics contact recorder error: '+self.error,flush=True)


def obstacle_shapes(world):
    shapes = {}
    root = ET.parse(world).getroot()
    models = root.findall('model') if root.tag == 'world' else root.findall('.//world/model')
    for model in models:
        name = model.get('name', '')
        if not ('obstacle' in name.lower() or name.startswith('mover_')):
            continue
        parts = []
        for link in model.findall('link'):
            lv = [float(v) for v in link.findtext('pose', '0 0 0 0 0 0').split()]
            for collision in link.findall('collision'):
                text = collision.findtext('geometry/box/size')
                if not text:
                    raise ValueError('unsupported obstacle collision: ' + name)
                size = [float(v) for v in text.split()]
                cv = [float(v) for v in collision.findtext('pose','0 0 0 0 0 0').split()]
                local = rl.se2_compose((lv[0],lv[1],lv[5]), (cv[0],cv[1],cv[5]))
                parts.append((*local, size[0], size[1]))
        if not parts:
            raise ValueError('obstacle has no box collision: ' + name)
        shapes[name] = parts
    return shapes


def record(args):
    import rclpy
    from gazebo_msgs.msg import ModelStates
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = Node('sim_groundtruth_recorder')
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    shapes = obstacle_shapes(args.world)
    os.makedirs(args.outdir, exist_ok=True)
    contacts=PhysicsContacts(node,args,shapes)
    stopping = [False]
    def stop(signum, frame): stopping[0] = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    count = [0]
    announced=[False]
    with open(os.path.join(args.outdir,'groundtruth.csv'),'w',newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['wall_t','sim_t','car_x','car_y','car_yaw',
                                               'obstacles','distances'])
        writer.writeheader()
        def on_state(msg):
            poses = dict(zip(msg.name, msg.pose))
            if args.car not in poses or any(n not in poses for n in shapes):
                return
            p = poses[args.car]
            car = (p.position.x,p.position.y,rl.yaw_from_quat(p.orientation),
                   args.body_length,args.body_width)
            bodies, distances = {}, {}
            for name, parts in shapes.items():
                p = poses[name]
                pose = (p.position.x,p.position.y,rl.yaw_from_quat(p.orientation))
                bodies[name] = [(*rl.se2_compose(pose, part[:3]), *part[3:]) for part in parts]
                distances[name] = min(rectangle_distance(car,b) for b in bodies[name])
            writer.writerow(dict(wall_t=time.time(), sim_t=node.get_clock().now().nanoseconds*1e-9,
                                 car_x=car[0],car_y=car[1],car_yaw=car[2],
                                 obstacles=json.dumps(bodies),distances=json.dumps(distances)))
            count[0] += 1
            if not announced[0] and contacts.ready.is_set():
                announced[0]=True
                f.flush()
                print('ground truth monitor ready: car=%s, obstacles=%s' % (args.car,list(shapes)),flush=True)
            elif count[0] % 50 == 0:
                f.flush()
        node.create_subscription(ModelStates,'/gazebo/model_states',on_state,qos_profile_sensor_data)
        try:
            while not stopping[0]:
                rclpy.spin_once(node,timeout_sec=.1)
        finally:
            f.flush()
            contacts.close()
            node.destroy_node()
            rclpy.shutdown()
    print('ground truth recorded %d samples' % count[0],flush=True)


def summarize(args):
    with open(os.path.join(args.outdir,'race_node_real.json')) as f:
        race = json.load(f)
    begin, end = race.get('started_wall_time'), race.get('ended_wall_time')
    if begin is None or end is None:
        raise ValueError('race report lacks absolute time window')
    if not (math.isfinite(begin) and math.isfinite(end) and end>begin):
        raise ValueError('invalid race time window')
    samples = []
    with open(os.path.join(args.outdir,'groundtruth.csv')) as f:
        for r in csv.DictReader(f):
            w = float(r['wall_t'])
            if begin <= w <= end:
                x,y,yaw=float(r['car_x']),float(r['car_y']),float(r['car_yaw'])
                bodies,distances=json.loads(r['obstacles']),json.loads(r['distances'])
                if (not all(math.isfinite(v) for v in (w,x,y,yaw))
                        or set(bodies)!=set(distances)
                        or any(not math.isfinite(v) or v<0. for v in distances.values())
                        or any(not parts or any(len(p)!=5 or not all(math.isfinite(v) for v in p)
                                   for p in parts) for parts in bodies.values())):
                    raise ValueError('invalid ground-truth sample')
                samples.append((w,x,y,yaw,bodies,distances))
    if len(samples) < 2:
        raise ValueError('insufficient ground-truth coverage')
    minima = {}
    bound = float('inf')
    max_gap = 0.
    stopped_since, max_stop = None, 0.
    hist = deque()
    previous = None
    radius = .5 * math.hypot(args.body_length,args.body_width)
    for w,x,y,yaw,bodies,distances in samples:
        for name,d in distances.items(): minima[name] = min(minima.get(name,float('inf')),d)
        hist.append((w,x,y))
        while len(hist)>2 and hist[0][0] < w-.5: hist.popleft()
        moving = math.hypot(x-hist[0][1],y-hist[0][2]) > .01
        if moving: stopped_since = None
        else:
            if stopped_since is None: stopped_since = w
            max_stop = max(max_stop,w-stopped_since)
        if previous is not None:
            pw,px,py,pyaw,pb,pd = previous
            if w<=pw or set(pb)!=set(bodies) or any(len(pb[n])!=len(bodies[n]) for n in pb):
                raise ValueError('nonmonotonic or incomplete ground-truth stream')
            max_gap = max(max_gap,w-pw)
            travel = math.hypot(x-px,y-py) + radius*abs(rl.wrap(yaw-pyaw))
            for name, parts in bodies.items():
                for old,new in zip(pb[name],parts):
                    obs_r = .5*math.hypot(new[3],new[4])
                    sweep = math.hypot(new[0]-old[0],new[1]-old[1]) + obs_r*abs(rl.wrap(new[2]-old[2]))
                    bound = min(bound,min(distances[name],pd[name])-travel-sweep)
        previous = (w,x,y,yaw,bodies,distances)
    coverage = (samples[0][0]-begin <= .25 and end-samples[-1][0] <= .5 and max_gap <= .2)
    contact = any(d <= 1e-8 for d in minima.values())
    # This bound assumes continuous motion between consecutive model-state samples;
    # it is a conservative swept check, not a Gazebo contact-sensor measurement.
    physics_ok=False;physics_contact=False;physics_samples=0;physics_gap=None
    contact_file=os.path.join(args.outdir,'physics_contacts.csv')
    geometry_file=os.path.join(args.outdir,'contact_geometry.json')
    if os.path.isfile(contact_file) and os.path.isfile(geometry_file):
        with open(geometry_file) as f:geom=json.load(f)
        with open(contact_file) as f:
            cr=[r for r in csv.DictReader(f) if begin-.1<=float(r['wall_t'])<=end+.1]
        if len(cr)>=2 and geom.get('all_robot_links'):
            physics_samples=len(cr)
            gaps=[float(b['sim_t'])-float(a['sim_t']) for a,b in zip(cr,cr[1:])]
            physics_gap=max(gaps)
            physics_ok=(float(cr[0]['wall_t'])<=begin+.1 and float(cr[-1]['wall_t'])>=end-.1
                        and all(0.<d<=float(geom['physics_step_s'])*1.01 for d in gaps)
                        and all(math.isfinite(float(r['lag_s'])) and -.1<=float(r['lag_s'])<=.2 for r in cr))
            physics_contact=any(json.loads(r['pairs']) for r in cr)
    body_overlap=contact
    contact=physics_contact
    certified = coverage and not contact and not body_overlap and (not minima or physics_ok)
    path_npz=getattr(args,'path_npz',None)
    if path_npz is None:
        manifest=Path(args.outdir,'source_manifest.json')
        if manifest.is_file():
            argv=json.loads(manifest.read_text()).get('arguments',[])
            if '--path-npz' in argv:path_npz=argv[argv.index('--path-npz')+1]
    if path_npz is not None and not os.path.isabs(path_npz):
        path_npz=str(Path(RACE).parents[1]/path_npz)
    actual_laps=None;lap_error=None
    try:
        if path_npz is not None:actual_laps=measured_laps(samples,path_npz)
        else:lap_error='path NPZ is missing; actual laps cannot be verified'
    except (OSError,ValueError,KeyError) as exc:lap_error=str(exc)
    requested=args.laps or race.get('laps_requested') or 3
    laps_ok=actual_laps is not None and actual_laps['completed']>=requested
    result = dict(samples=len(samples), coverage_ok=coverage, max_sample_gap_s=max_gap,
                  min_distance_by_obstacle=minima, any_contact_measured=contact,
                  swept_clearance_lower_bound_m=None if not minima else bound,
                  contact_free_certified=certified, max_standstill_s=max_stop,
                  physics_contact_coverage_ok=physics_ok,physics_contact_samples=physics_samples,
                  physics_max_sim_gap_s=physics_gap,physics_obstacle_contact=physics_contact,
                  body_box_overlap_detected=body_overlap,
                  distance_geometry='body box only; full-car contact from all-link Gazebo physics',
                  groundtruth_laps=actual_laps,groundtruth_laps_ok=laps_ok,lap_verification_error=lap_error,
                  laps=race.get('lap_count'), exit_reason=race.get('exit_reason'),
                  pass_run=bool(race.get('lap_count',0)>=(args.laps or race.get('laps_requested') or 3)
                                and str(race.get('exit_reason','')).startswith('completed ')
                                and laps_ok and certified and max_stop<4.5))
    with open(os.path.join(args.outdir,'groundtruth_summary.json'),'w') as f:
        json.dump(result,f,indent=2)
    print(json.dumps(result,sort_keys=True))
    return result


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--world')
    p.add_argument('--outdir',required=True)
    p.add_argument('--car',default='limo')
    p.add_argument('--body-length',type=float,default=.19)
    p.add_argument('--body-width',type=float,default=.31)
    p.add_argument('--summarize',action='store_true')
    p.add_argument('--laps',type=int,default=None)
    p.add_argument('--path-npz',help='fixed circuit used only to verify actual world-pose laps')
    args=p.parse_args()
    if args.summarize: summarize(args)
    elif args.world: record(args)
    else: p.error('--world is required for recording')

if __name__=='__main__': main()
