#!/usr/bin/env python3
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
import rclpy._rclpy_pybind11
import rclpy.executors
from rclpy.node import Node
from nav_msgs.msg import Odometry

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
CONFIG_DIR = os.path.join(WS, 'mapping_config')
MAP_STEM = os.path.join(WS, 'maps', 'track_newmap')
ODOM_NPY = os.path.join(HERE, 'lap_odom.npy')
MIN_STEP = 0.05


class OdomRecorder(Node):
    def __init__(self):
        super().__init__('lap_odom_recorder')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.pts = []
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)

    def on_odom(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.pts:
            px, py = self.pts[-1]
            if (x - px) ** 2 + (y - py) ** 2 < MIN_STEP ** 2:
                return
        self.pts.append((x, y))


def spawn(args, log):
    return subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, preexec_fn=os.setsid)


def stop(proc):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=5)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            pass


def main():
    os.makedirs(os.path.dirname(MAP_STEM), exist_ok=True)
    devnull = open(os.devnull, 'w')
    grid = spawn(['ros2', 'run', 'cartographer_ros', 'cartographer_occupancy_grid_node',
                  '-resolution', '0.05', '-publish_period_sec', '1.0',
                  '--ros-args', '-p', 'use_sim_time:=true'], devnull)
    carto = spawn(['ros2', 'run', 'cartographer_ros', 'cartographer_node',
                   '-configuration_directory', CONFIG_DIR,
                   '-configuration_basename', 'limo_2d.lua',
                   '--ros-args', '-p', 'use_sim_time:=true',
                   '--ros-args', '--log-level', 'warn'], devnull)
    time.sleep(3.0)

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = OdomRecorder()
    stopping = {'now': False}

    def on_sigint(signum, frame):
        stopping['now'] = True

    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigint)
    print('', flush=True)
    print('=' * 70, flush=True)
    print('  MAPPING RUNNING - drive one lap with teleop, then press Ctrl+C here', flush=True)
    print('=' * 70, flush=True)
    print('', flush=True)
    try:
        while not stopping['now']:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException,
            rclpy._rclpy_pybind11.RCLError):
        pass

    pts = np.array(node.pts, dtype=np.float64) if node.pts else np.zeros((0, 2))
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

    if len(pts) >= 20:
        np.save(ODOM_NPY, pts)
        length = float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())
        print(f'recorded {len(pts)} odom points, {length:.2f} m -> {ODOM_NPY}', flush=True)
    else:
        print(f'WARNING: only {len(pts)} odom points recorded, not saving a lap seed', flush=True)

    print('saving map...', flush=True)
    r = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', MAP_STEM,
                        '--ros-args', '-p', 'map_subscribe_transient_local:=false',
                        '-p', 'use_sim_time:=true'],
                       capture_output=True, text=True, timeout=60)
    ok = os.path.isfile(MAP_STEM + '.yaml') and os.path.isfile(MAP_STEM + '.pgm')
    stop(carto)
    stop(grid)
    if ok:
        print(f'map saved: {MAP_STEM}.yaml', flush=True)
        print('', flush=True)
        print('building global path...', flush=True)
        pc = subprocess.run([sys.executable, os.path.join(HERE, 'precompute_path.py')],
                            capture_output=False, text=True)
        if pc.returncode != 0:
            print('', flush=True)
            print('PATH BUILD FAILED - run it yourself:', flush=True)
            print('  python3 complete/precompute_path.py', flush=True)
            return 1
        print('', flush=True)
        print('next:  python3 complete/race_node.py', flush=True)
    else:
        print('MAP SAVE FAILED', flush=True)
        print((r.stdout or '') + (r.stderr or ''), flush=True)
        print('retry:  ros2 run nav2_map_server map_saver_cli -f ' + MAP_STEM +
              ' --ros-args -p map_subscribe_transient_local:=false -p use_sim_time:=true', flush=True)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
