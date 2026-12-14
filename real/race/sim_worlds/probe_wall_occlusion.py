import argparse
import json
import math
import os
from pathlib import Path
import statistics
import sys
import time
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from race_node_real import RaceNodeReal, SENSOR, yaw_from_quat
import racelib as rl
import relocalize as rz


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenario', type=Path)
    ap.add_argument('map_yaml', type=Path)
    ap.add_argument('config', type=Path)
    ap.add_argument('--seconds', type=float, default=7.0)
    args = ap.parse_args()
    scenario = json.loads(args.scenario.read_text())
    actual = scenario['spawn']
    cfg = yaml.safe_load(args.config.read_text())
    search = rz.config(cfg['race']['localization']['search'])
    lidar_x = .124
    free, occ, res, origin, _ = rl.load_map(str(args.map_yaml))
    drivable = rl.drivable_mask(free, occ, res, origin, actual[:2], hole_fill_max_m2=0.)
    field = rl.WallField(drivable, res, origin, max_dist=4.)
    evaluator = SimpleNamespace(scan=None, scan_usable=True, reloc_cfg=search, reloc_inside=None,
                                localization_field=field, lidar_x=lidar_x, lidar_y=0., lidar_yaw=0.)
    rclpy.init()
    node = rclpy.create_node('wall_occlusion_probe', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
    samples, latest_pose, last_utc = [], None, -math.inf

    def amcl(msg):
        nonlocal latest_pose
        p = msg.pose.pose
        q = p.orientation
        latest_pose = (p.position.x, p.position.y, yaw_from_quat(q.x, q.y, q.z, q.w)), msg.pose.covariance

    def scan(msg):
        nonlocal last_utc
        now = time.monotonic()
        if now - last_utc < .20:
            return
        last_utc = now
        evaluator.scan = msg
        actual_error, beams = RaceNodeReal.scan_match_cost(evaluator, actual)
        sample = dict(beams=beams, raw_beams=len(msg.ranges), actual_error_m=actual_error)
        if latest_pose is not None:
            pose, cov = latest_pose
            match, _ = RaceNodeReal.scan_match_cost(evaluator, pose)
            sample.update(amcl_error_m=match, xy_error_m=math.dist(pose[:2], actual[:2]),
                          yaw_error_rad=abs(rl.wrap(pose[2] - actual[2])), yaw_variance=float(cov[35]))
        samples.append(sample)

    node.create_subscription(LaserScan, cfg['topics']['scan'], scan, SENSOR)
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', amcl, 10)
    refresh = node.create_client(Empty, '/request_nomotion_update')
    start = time.monotonic()
    last_refresh = -math.inf
    try:
        while time.monotonic() - start < args.seconds:
            rclpy.spin_once(node, timeout_sec=.15)
            now = time.monotonic()
            if now - last_refresh >= 1.0 and refresh.service_is_ready():
                refresh.call_async(Empty.Request())
                last_refresh = now
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not samples or not any('amcl_error_m' in s for s in samples):
        raise SystemExit('need a scan and AMCL estimate')
    limit = float(cfg['race']['selfcheck']['match_max_m'])
    scores = [s['actual_error_m'] for s in samples if s['actual_error_m'] is not None]
    report = dict(samples=samples, match_limit_m=limit,
                  true_pose_p50_m=statistics.median(scores),
                  true_pose_refusals=sum(score > limit for score in scores))
    for key in ('amcl_error_m', 'xy_error_m', 'yaw_error_rad', 'yaw_variance'):
        values = [s.get(key) for s in samples if s.get(key) is not None]
        report[f'{key}_p50'] = statistics.median(values) if values else None
    folder = Path(os.environ['LIMO_LOGDIR'])
    (folder / 'wall_occlusion.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({key: val for key, val in report.items() if key != 'samples'}))


if __name__ == '__main__':
    main()
