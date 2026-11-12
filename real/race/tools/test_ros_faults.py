#!/usr/bin/env python3
"""Off-hardware process-level checks, in a private DDS domain, without /clock.

Uses synthetic TF/scan/odom/AMCL only. No driver or device is launched. --force
bypasses the intentionally absent vehicle-status message in this test fixture.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import yaml

RACE=Path(__file__).resolve().parents[1]
WS=RACE.parent.parent


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--path-npz',required=True)
    ap.add_argument('--outdir',required=True)
    ap.add_argument('--domain',type=int,default=224)
    args=ap.parse_args()
    if not 200<=args.domain<=229:ap.error('use a dedicated test domain 200..229')
    os.environ['ROS_DOMAIN_ID']=str(args.domain)
    os.environ['ROS_LOCALHOST_ONLY']='1'
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from geometry_msgs.msg import Twist,TransformStamped,PoseWithCovarianceStamped
    from sensor_msgs.msg import LaserScan,Imu
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool
    from std_srvs.srv import Empty
    from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
    out=Path(args.outdir).resolve();out.mkdir(parents=True,exist_ok=True)
    fixture_cfg=yaml.safe_load((RACE.parent/'config/default_PRO.yaml').read_text())
    fixture_cfg['race']['selfcheck']['require_limo_status']=False
    (out/'fixture_config.yaml').write_text(yaml.safe_dump(fixture_cfg))
    data=np.load(args.path_npz);xy=data['path_xy'][0];yaw=float(data['path_heading'][0])
    rclpy.init()
    node=Node('isolated_synthetic_fault_fixture')
    sensor=qos_profile_sensor_data
    scan_pub=node.create_publisher(LaserScan,'/scan',sensor)
    odom_pub=node.create_publisher(Odometry,'/odom',sensor)
    imu_pub=node.create_publisher(Imu,'/imu',sensor)
    pose_pub=node.create_publisher(PoseWithCovarianceStamped,'/amcl_pose',
                                  QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    estop_pub=node.create_publisher(Bool,'/race/estop',10)
    tf=TransformBroadcaster(node);static=StaticTransformBroadcaster(node)
    mount=TransformStamped();mount.header.frame_id='base_link';mount.child_frame_id='laser_link'
    mount.transform.translation.x=.124;mount.transform.rotation.w=1.
    static.sendTransform(mount)
    enabled={'scan':True,'tf':True,'odom':True,'bad_cov':False,'bad_scan':False,
             'old_odom':False,'near_return':False}
    commands=[];nomotion=[0]
    def on_cmd(msg):commands.append((time.monotonic(),msg.linear.x,msg.angular.z))
    node.create_subscription(Twist,'/cmd_vel',on_cmd,10)
    def on_nomotion(request,response):
        nomotion[0]+=1;enabled['bad_cov']=False
        return response
    node.create_service(Empty,'/request_nomotion_update',on_nomotion)
    def tick():
        stamp=(node.get_clock().now()-rclpy.duration.Duration(seconds=.04)).to_msg()
        if enabled['tf']:
            a=TransformStamped();a.header.frame_id='map';a.child_frame_id='odom';a.header.stamp=stamp
            a.transform.rotation.w=1.
            b=TransformStamped();b.header.frame_id='odom';b.child_frame_id='base_link';b.header.stamp=stamp
            b.transform.translation.x=float(xy[0]);b.transform.translation.y=float(xy[1])
            b.transform.rotation.z=math.sin(yaw/2);b.transform.rotation.w=math.cos(yaw/2)
            tf.sendTransform([a,b])
        if enabled['odom']:
            o=Odometry();o.header.frame_id='odom';o.child_frame_id='base_link';o.header.stamp=stamp
            o.pose.pose.position.x=float(xy[0]);o.pose.pose.position.y=float(xy[1]);o.pose.pose.orientation.w=1.
            if enabled['old_odom']:o.header.stamp.sec-=2
            odom_pub.publish(o)
        imu=Imu();imu.header.stamp=stamp;imu.header.frame_id='imu_link';imu.orientation.w=1.
        imu_pub.publish(imu)
        p=PoseWithCovarianceStamped();p.header.frame_id='map';p.header.stamp=stamp
        p.pose.pose.orientation.w=1.;p.pose.covariance[0]=.6 if enabled['bad_cov'] else .01
        p.pose.covariance[7]=.01;p.pose.covariance[35]=.01;pose_pub.publish(p)
        if enabled['scan']:
            s=LaserScan();s.header.frame_id='laser_link'
            s.header.stamp=(node.get_clock().now()-rclpy.duration.Duration(seconds=.09)).to_msg()
            s.angle_min=-2.1;s.angle_max=2.1;s.angle_increment=4.2/719
            s.range_min=.05;s.range_max=8.
            s.ranges=[float('nan') if enabled['bad_scan'] else float('inf')]*720
            if enabled['near_return']:s.ranges[360]=.06
            scan_pub.publish(s)
    node.create_timer(.05,tick)
    executor=rclpy.executors.SingleThreadedExecutor();executor.add_node(node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    flag=out/'block_planner'
    flag.unlink(missing_ok=True)
    wrapper=out/'runner.py'
    wrapper.write_text('import sys,time\nfrom pathlib import Path\nsys.path.insert(0,'+repr(str(RACE))+')\n'
                       'import race_node_real as rn\nold=rn.ob.AvoidPlanner.plan\n'
                       'def delay(*a,**kw):\n if Path('+repr(str(flag))+').exists():time.sleep(2.2)\n return old(*a,**kw)\n'
                       'rn.ob.AvoidPlanner.plan=delay\nsys.exit(rn.main())\n')
    report={'domain':args.domain,'use_sim_time':False,'checks':[]}
    proc=None
    def wait_for(label,predicate,timeout=5.):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            if predicate():
                report['checks'].append({'name':label,'pass':True});return
            if proc.poll() is not None:raise AssertionError(label+': race process exited')
            time.sleep(.03)
        raise AssertionError(label+': timeout')
    def driving():
        return bool(commands and commands[-1][1]>.05 and time.monotonic()-commands[-1][0]<.3)
    def stopped_since(t):
        recent=[c for c in commands if c[0]>=t]
        return len(recent)>=4 and all(abs(v)+abs(w)<1e-8 for _,v,w in recent[-4:])
    try:
        with (out/'process.log').open('w') as log:
            proc=subprocess.Popen([sys.executable,'-u',str(wrapper),'--model','PRO','--yes','--force',
                '--config',str(out/'fixture_config.yaml'),'--map-name','sim_track','--path-npz',str(Path(args.path_npz).resolve()),
                '--odom-topic','/odom','--logdir',str(out),'--duration','120','--timeout','130'],
                cwd=WS,stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT,text=True)
            wait_for('real-clock startup without /clock',driving,22.)
            t=time.monotonic();enabled['near_return']=True
            wait_for('raw near return stops without map obstacle classification',
                     lambda:stopped_since(t),2.)
            enabled['near_return']=False
            wait_for('raw near return clearing restores driving',driving,4.)
            for name,deadline in [('scan',2.6),('tf',1.5),('odom',1.5)]:
                t=time.monotonic();enabled[name]=False
                wait_for(name+' loss stops output',lambda:stopped_since(t),deadline)
                enabled[name]=True
                wait_for(name+' return clears the stop',driving,5.)
            for bad,label in [('bad_scan','NaN scan'),('old_odom','old-stamped odometry')]:
                t=time.monotonic();enabled[bad]=True
                wait_for(label+' stream stops despite fresh arrival',lambda:stopped_since(t),1.5)
                enabled[bad]=False
                wait_for(label+' recovery restores driving',driving,5.)
            t=time.monotonic();flag.touch()
            wait_for('blocked planner leaves control running and stops stale plan',
                     lambda:stopped_since(t),4.2)
            flag.unlink()
            wait_for('fresh planner result restores driving',driving,6.)
            t=time.monotonic();enabled['bad_cov']=True
            wait_for('untrusted covariance requests stationary AMCL update',lambda:nomotion[0]>0,2.)
            wait_for('stationary AMCL recovery clears covariance hold',driving,3.)
            estop_pub.publish(Bool(data=True));t=time.monotonic()
            wait_for('estop assertion stops',lambda:stopped_since(t),1.5)
            estop_pub.publish(Bool(data=False));time.sleep(.5)
            if not stopped_since(t):raise AssertionError('estop release restarted without go')
            report['checks'].append({'name':'estop release remains disarmed','pass':True})
            proc.stdin.write('go\n');proc.stdin.flush()
            wait_for('new go rearms after estop',driving,3.)
            proc.send_signal(signal.SIGTERM)
            code=proc.wait(timeout=7.)
            time.sleep(.2)
            if code!=143:raise AssertionError('SIGTERM returned '+str(code))
            if not commands or commands[-1][1:]!=(0.,0.):raise AssertionError('nonzero final command')
            report['checks'].append({'name':'SIGTERM exits promptly with final zero','pass':True})
            for script,action in [('ackermann_test','odom_loss'),('ackermann_test','SIGTERM'),('quick_calib','SIGTERM')]:
                commands.clear();enabled['odom']=True
                child_dir=out/(script+'_'+action);child_dir.mkdir(exist_ok=True)
                with (child_dir/'process.log').open('w') as diag_log:
                    proc=subprocess.Popen([sys.executable,'-u',str(RACE.parent/'diag'/(script+'.py')),
                        '--model','PRO','--stand','--force-mode','--yes','--timeout','40',
                        '--logdir',str(child_dir)],cwd=WS,stdin=subprocess.DEVNULL,
                        stdout=diag_log,stderr=subprocess.STDOUT)
                    wait_for(script+' synthetic diagnostic reaches motion ('+action+')',driving,12.)
                    if action=='odom_loss':enabled['odom']=False
                    else:
                        for _ in range(3):
                            proc.send_signal(signal.SIGTERM);time.sleep(.02)
                    code=proc.wait(timeout=5.);time.sleep(.1)
                    if code!=2:raise AssertionError(script+' exit '+str(code))
                    if not commands or commands[-1][1:]!=(0.,0.):
                        raise AssertionError(script+' nonzero final diagnostic output')
                    report['checks'].append({'name':script+' '+action+' ends with zero and incomplete verdict','pass':True})
                enabled['odom']=True
            report['pass']=True
    except Exception as exc:
        report['pass']=False;report['error']=str(exc)
    finally:
        flag.unlink(missing_ok=True)
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:proc.wait(timeout=7.)
            except subprocess.TimeoutExpired:proc.kill();proc.wait()
        executor.shutdown();thread.join(2.);node.destroy_node();rclpy.shutdown()
        (out/'fault_test.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2))
    return 0 if report.get('pass') else 1


if __name__=='__main__':sys.exit(main())
