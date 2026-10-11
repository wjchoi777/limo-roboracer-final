#!/usr/bin/env python3
import argparse, json, math, os, re, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker

WS = '/home/wj/LIMO_GAZEBO/ws_limo_humble'
Q1W = os.path.join(WS, 'src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world')

BODY_X, BODY_Y = 0.19, 0.31
START_X = 0.2
OBS_BOXES = [(5.0, -0.087847578, 0.3, 0.8), (-3.0, 3.054242265, 0.3, 0.8), (-8.0, 1.145160234, 0.3, 1.0)]


def load_obstacles(world_path):
    text = open(world_path).read()
    out = []
    for m in re.finditer(r'<model name="[^"]*obstacle[^"]*">(.*?)</model>', text, re.S):
        b = m.group(1)
        pose = re.search(r'<pose>([^<]+)</pose>', b).group(1).split()
        size = re.search(r'<size>([^<]+)</size>', b).group(1).split()
        out.append((float(pose[0]), float(pose[1]), float(size[0]), float(size[1])))
    return out


def load_boxes(world_path, pattern):
    text = open(world_path).read()
    out = []
    for pose, size in re.findall(
            r'<collision name="' + pattern + r'">\s*<pose>([^<]+)</pose>\s*<geometry>\s*<box>\s*<size>([^<]+)</size>', text):
        v = [float(a) for a in pose.split()]
        s = [float(a) for a in size.split()]
        out.append((v[0], v[1], s[0], s[1]))
    return np.array(out) if out else np.zeros((0, 4))


def body_outline(x, y, yaw, n=24):
    hx, hy = BODY_X / 2, BODY_Y / 2
    c, s = math.cos(yaw), math.sin(yaw)
    e = []
    for t in np.linspace(-hx, hx, n):
        e += [(t, -hy), (t, hy)]
    for t in np.linspace(-hy, hy, n):
        e += [(-hx, t), (hx, t)]
    p = np.array(e)
    return np.stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]], axis=1)


def box_outline(cx, cy, sx, sy, step=0.02):
    nx = max(2, int(sx / step) + 1)
    ny = max(2, int(sy / step) + 1)
    e = []
    for t in np.linspace(-sx / 2, sx / 2, nx):
        e += [(cx + t, cy - sy / 2), (cx + t, cy + sy / 2)]
    for t in np.linspace(-sy / 2, sy / 2, ny):
        e += [(cx - sx / 2, cy + t), (cx + sx / 2, cy + t)]
    return np.array(e)


def poly_box_dist(poly, box):
    cx, cy, sx, sy = box
    dx = np.maximum(np.abs(poly[:, 0] - cx) - sx / 2.0, 0.0)
    dy = np.maximum(np.abs(poly[:, 1] - cy) - sy / 2.0, 0.0)
    d1 = np.sqrt(dx ** 2 + dy ** 2).min()
    bo = box_outline(*box)
    d2 = np.sqrt(((bo[:, None, :] - poly[None, :, :]) ** 2).sum(axis=2)).min()
    return min(d1, d2)


class Trial(Node):
    def __init__(self, a):
        super().__init__('monitor_trial')
        self.a = a
        self.walls = load_boxes(Q1W, r'wall_\d+')
        if a.world and os.path.isfile(a.world):
            ob = load_obstacles(a.world)
        else:
            ob = OBS_BOXES if a.q2 else []
        self.obs_list = ob
        self.obs_boxes = np.array(ob) if ob else np.zeros((0, 4))
        self.t0 = None
        self.wall0 = time.time()
        self.prev = None
        self.cross = []
        self.min_wall = 1e9
        self.min_obs = 1e9
        self.min_wall_pos = None
        self.min_obs_pos = None
        self.max_rl = 0.0
        self.max_rr = 0.0
        self.contact_wall = 0
        self.contact_obs = 0
        self.last_move_t = 0.0
        self.last_xy = None
        self.done = None
        self.obs_marker_counts = []
        self.obs_marker_pts = []
        self.local_path_nonzero = 0
        self.local_path_msgs = 0
        self.wall_tree_c = self.walls[:, :2]
        self.cmd = (0.0, 0.0)
        self.acmd = (0.0, 0.0)
        self.jvel = (0.0, 0.0, 0.0, 0.0)
        self.trace = open(a.out + '.csv', 'w') if a.out else None
        if self.trace:
            self.trace.write('t,wall,x,y,yaw,cmd_v,cmd_w,ack_v,ack_s,rl,rr,fl,fr\n')
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', (m.linear.x, m.angular.z)), 20)
        self.create_subscription(Twist, '/ackermann_controller/cmd_vel', lambda m: setattr(self, 'acmd', (m.linear.x, m.angular.z)), 20)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(JointState, '/joint_states', self.on_joint, 20)
        self.create_subscription(Marker, '/obstacles', self.on_obs, 10)
        self.create_subscription(Path, '/local_path', self.on_local, 10)

    def on_joint(self, m):
        for nm, acc in (('rear_left_wheel_joint', 'rl'), ('rear_right_wheel_joint', 'rr')):
            if nm in m.name:
                v = abs(m.velocity[m.name.index(nm)])
                if acc == 'rl':
                    self.max_rl = max(self.max_rl, v)
                else:
                    self.max_rr = max(self.max_rr, v)
        try:
            self.jvel = tuple(m.velocity[m.name.index(j)] for j in
                              ('rear_left_wheel_joint', 'rear_right_wheel_joint',
                               'front_left_wheel_joint', 'front_right_wheel_joint'))
        except (ValueError, IndexError):
            pass

    def on_obs(self, m):
        self.obs_marker_counts.append(len(m.points))
        if m.points:
            self.obs_marker_pts.append(np.array([[p.x, p.y] for p in m.points]))
            if len(self.obs_marker_pts) > 400:
                self.obs_marker_pts.pop(0)

    def on_local(self, m):
        self.local_path_msgs += 1
        if len(m.poses) > 1:
            self.local_path_nonzero += 1

    def on_odom(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = t
        el = t - self.t0
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = p.x, p.y
        poly = body_outline(x, y, yaw)
        near = np.where(np.hypot(self.wall_tree_c[:, 0] - x, self.wall_tree_c[:, 1] - y) < 1.6)[0]
        for i in near:
            d = poly_box_dist(poly, self.walls[i])
            if d < self.min_wall:
                self.min_wall = d
                self.min_wall_pos = (round(x, 3), round(y, 3), round(el, 2))
            if d <= 1e-6:
                self.contact_wall += 1
        for b in self.obs_boxes:
            if math.hypot(b[0] - x, b[1] - y) < 2.0:
                d = poly_box_dist(poly, b)
                if d < self.min_obs:
                    self.min_obs = d
                    self.min_obs_pos = (round(x, 3), round(y, 3), round(el, 2))
                if d <= 1e-6:
                    self.contact_obs += 1
        if self.trace:
            self.trace.write(f'{el:.3f},{time.time() - self.wall0:.3f},{x:.4f},{y:.4f},{yaw:.4f},{self.cmd[0]:.3f},{self.cmd[1]:.3f},'
                             f'{self.acmd[0]:.3f},{self.acmd[1]:.3f},'
                             f'{self.jvel[0]:.3f},{self.jvel[1]:.3f},{self.jvel[2]:.3f},{self.jvel[3]:.3f}\n')
        if self.prev is not None:
            px, py = self.prev
            if px < START_X <= x and abs(y - 1.0) < 2.5:
                self.cross.append(el)
        self.prev = (x, y)
        if self.last_xy is None or math.hypot(x - self.last_xy[0], y - self.last_xy[1]) > 0.02:
            self.last_xy = (x, y)
            self.last_move_t = el
        if max(self.max_rl, self.max_rr) > self.a.diverge:
            self.done = 'diverged'
        elif len(self.cross) >= 2:
            self.done = 'completed'
        elif el > 12.0 and el - self.last_move_t > 5.0:
            self.done = 'stopped'
        elif el > self.a.duration:
            self.done = 'timeout'

    def report(self):
        lap = (self.cross[1] - self.cross[0]) if len(self.cross) >= 2 else None
        det = []
        if self.obs_marker_pts and self.obs_list:
            allp = np.vstack(self.obs_marker_pts)
            for i, b in enumerate(self.obs_list, 1):
                d = np.hypot(allp[:, 0] - b[0], allp[:, 1] - b[1])
                det.append({'obs': i, 'cells_within_0.8m': int((d < 0.8).sum())})
        return {
            'result': self.done or 'incomplete',
            'lap_time_sim': None if lap is None else round(lap, 2),
            'crossings': [round(c, 2) for c in self.cross],
            'min_wall_dist_body': round(self.min_wall, 4) if self.min_wall < 1e8 else None,
            'min_wall_at': self.min_wall_pos,
            'min_obs_dist_body': round(self.min_obs, 4) if self.min_obs < 1e8 else None,
            'min_obs_at': self.min_obs_pos,
            'wall_contact_samples': self.contact_wall,
            'obs_contact_samples': self.contact_obs,
            'max_rear_left': round(self.max_rl, 2),
            'max_rear_right': round(self.max_rr, 2),
            'obstacles_marker_max': max(self.obs_marker_counts) if self.obs_marker_counts else 0,
            'obstacle_detect': det,
            'local_path_msgs': self.local_path_msgs,
            'local_path_with_poses': self.local_path_nonzero,
        }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--q2', action='store_true')
    ap.add_argument('--world', default='')
    ap.add_argument('--duration', type=float, default=150.0)
    ap.add_argument('--diverge', type=float, default=60.0)
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    rclpy.init()
    n = Trial(a)
    n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    w0 = time.time()
    while rclpy.ok() and n.done is None and time.time() - w0 < 1200:
        rclpy.spin_once(n, timeout_sec=0.2)
    r = n.report()
    print('TRIAL_JSON ' + json.dumps(r))
    if a.out:
        open(a.out, 'w').write(json.dumps(r, indent=1))
    if n.trace:
        n.trace.close()
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
