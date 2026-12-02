#!/usr/bin/env python3
import argparse
import math
import os
import signal
import socket
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REAL_DIR = os.path.dirname(HERE)
REPO_DIR = os.path.dirname(REAL_DIR)
CONFIG_DIR = os.path.join(REAL_DIR, 'config')
LOG_ROOT = os.path.join(REPO_DIR, 'logs')


KNOWN_MODELS = ('PRO', 'LIMO1', 'SIM')

STOP_SPEED_MPS = 1e-6


def stop_safe_cmd(v, omega):
    if abs(float(v)) <= STOP_SPEED_MPS and float(omega) == 0.0:
        return STOP_SPEED_MPS, 0.0
    return float(v), float(omega)


def validate_safety_keys(cfg):
    if not isinstance(cfg,dict):
        return False,['config root must be a mapping']
    problems = []
    need = (('race.control.kappa_max', 0.1, 10.0),
            ('race.control.rate_hz', 1.0, 200.0),
            ('vehicle.wheelbase_m', 0.05, 2.0))
    optional=(('race.tf.stop_after_s',.05,5.),
              ('race.tf.slow_after_s',0.,5.),
              ('race.tf.slow_factor',0.,1.),
              ('race.obs2.plan_age.stop_after_s',.05,10.),
              ('race.obs2.plan_age.scan_stop_after_s',.05,10.),
              ('race.obs2.plan_age.slow_after_s',0.,10.),
              ('race.obs2.plan_age.slow_factor',0.,1.),
              ('race.control.kappa_rate_limit',.01,100.),
              ('race.obs2.rejoin.clear_heading_err_rad',.01,math.pi / 2.),
              ('body.length_m',.05,2.),('body.width_m',.05,2.),
              ('body.sim_length_m',.05,2.),('body.sim_width_m',.05,2.),
              ('limits.a_long_max',.01,10.))
    for dotted, lo, hi in need+optional:
        cur = cfg
        missing = False
        for part in dotted.split('.'):
            if not isinstance(cur, dict) or part not in cur:
                missing = True
                break
            cur = cur[part]
        if missing:
            if any(dotted==p[0] for p in need):
                problems.append('%s is missing' % dotted)
            continue
        try:
            val = float(cur)
        except (TypeError, ValueError):
            problems.append('%s is not a number: %r' % (dotted, cur))
            continue
        if not (lo <= val <= hi):
            problems.append('%s = %g is outside the sane range %g..%g'
                            % (dotted, val, lo, hi))
    race=cfg.get('race')
    modes=race.get('modes') if isinstance(race,dict) else None
    if not isinstance(modes,dict) or not modes:
        problems.append('race.modes is missing')
        modes={}
    for name, m in modes.items():
        sp = m.get('speed_max') if isinstance(m,dict) else None
        if sp is None:
            problems.append('race.modes.%s.speed_max is missing' % name)
        else:
            try:
                spv = float(sp)
            except (TypeError, ValueError):
                problems.append('race.modes.%s.speed_max is not a number' % name)
                continue
            if not (0.0 < spv <= 5.0):
                problems.append('race.modes.%s.speed_max = %g is outside 0..5 m/s'
                                % (name, spv))
    return (not problems), problems


BOARD_FILES = ('/proc/device-tree/model',
               '/sys/firmware/devicetree/base/model',
               '/etc/nv_tegra_release')


def board_string():
    for path in BOARD_FILES:
        try:
            with open(path, 'rb') as fh:
                raw = fh.read().decode('utf-8', 'replace').replace('\x00', '').strip()
        except OSError:
            continue
        if raw:
            return raw, path
    return '', 'none of %s could be read' % ', '.join(BOARD_FILES)


def detect_model(override=None):
    if override:
        if override not in KNOWN_MODELS:
            raise ValueError('unknown model %r, expected one of %s'
                             % (override, ', '.join(KNOWN_MODELS)))
        return override, 'override'
    env = os.environ.get('LIMO_MODEL')
    if env:
        if env not in KNOWN_MODELS:
            raise ValueError('LIMO_MODEL=%r is not one of %s'
                             % (env, ', '.join(KNOWN_MODELS)))
        return env, 'environment LIMO_MODEL'
    raw, where = board_string()
    low = raw.lower()
    if 'orin' in low:
        return 'PRO', raw
    if 'nano' in low or 'tegra' in low or 'jetson' in low:
        return 'LIMO1', raw
    return 'SIM', raw or where


def model_refusal(model, raw, sim):
    if sim or model != 'SIM':
        return None
    return ('\n'.join([
        '=' * 72,
        '  REFUSING TO START: 기종을 판별할 수 없다.',
        '  읽어 본 곳: %s' % ', '.join(BOARD_FILES),
        '  읽은 값: %r' % raw,
        '  이 상태로는 어느 차의 설정을 써야 하는지 알 수 없어 추측하지 않는다.',
        '  다음 행동: 같은 명령에 --model PRO 또는 --model LIMO1 을 붙이거나,',
        '            도커 명령에 -e LIMO_MODEL=PRO (또는 LIMO1) 을 준다.',
        '  시뮬이면 --sim 을 붙인다.',
        '=' * 72]))


def interrupt_on_signals(signums=(signal.SIGINT, signal.SIGTERM)):
    def handler(signum, frame):
        raise KeyboardInterrupt('signal %d' % signum)
    for signum in signums:
        signal.signal(signum, handler)
    return handler


def hostname():
    try:
        return socket.gethostname()
    except OSError:
        return 'unknown-host'


CONFIG_BY_MODEL = {'PRO': 'robot.yaml', 'LIMO1': 'default_LIMO1.yaml',
                   'SIM': 'robot.yaml'}


def config_for(model):
    return os.path.join(CONFIG_DIR, CONFIG_BY_MODEL.get(model, 'robot.yaml'))


def load_config(model, path=None):
    if path is None:
        path = config_for(model)
    with open(path) as fh:
        return yaml.safe_load(fh), path


def run_tag(model, host=None):
    return '%s_%s_%s' % (model, host or hostname(), time.strftime('%Y%m%d_%H%M%S'))


def make_logdir(model, host=None):
    d = os.path.join(LOG_ROOT, run_tag(model, host))
    os.makedirs(d, exist_ok=True)
    return d


def base_parser(description):
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument('--model', choices=['PRO', 'LIMO1', 'SIM'],
                    help='force the model instead of reading /proc/device-tree/model')
    ap.add_argument('--config', help='config yaml to use instead of real/config/default_<model>.yaml')
    ap.add_argument('--sim', action='store_true',
                    help='Gazebo: skip the motion_mode check, tolerate missing real-robot topics')
    ap.add_argument('--yes', action='store_true', help='answer every prompt automatically')
    ap.add_argument('--timeout', type=float, default=None,
                    help='overall wall-clock limit in seconds (default from config, 300)')
    ap.add_argument('--logdir', help='write into this directory instead of logs/<model>_<host>_<stamp>')
    return ap


class Session:
    def __init__(self, args, description, drives=False):
        self.args = args
        self.model, self.model_raw = detect_model(args.model)
        self.host = hostname()
        self.cfg, self.cfg_path = load_config(self.model, args.config)
        self.sim = bool(args.sim)
        refusal = model_refusal(self.model, self.model_raw, self.sim)
        if refusal is not None:
            raise SystemExit(refusal)
        ok, problems = validate_safety_keys(self.cfg)
        if not ok and drives:
            print('config %s failed validation:' % self.cfg_path)
            for pr in problems:
                print('  - %s' % pr)
            if not bool(getattr(args, 'force', False)):
                raise SystemExit('refusing to drive on an invalid config; '
                                 'pass --force to override')
            print('  --force given, continuing on an invalid config')
        elif not ok:
            print('config %s has validation problems (not driving, continuing):'
                  % self.cfg_path)
            for pr in problems:
                print('  - %s' % pr)
        self.auto = bool(args.yes)
        limit = args.timeout
        if limit is None:
            limit = float(self.cfg.get('diag', {}).get('script_timeout_s', 300))
        self.timeout = float(limit)
        self.t_start = time.time()
        self.logdir = args.logdir or make_logdir(self.model, self.host)
        os.makedirs(self.logdir, exist_ok=True)
        self.missing = []
        print('model=%s hostname=%s config=%s' % (self.model, self.host, self.cfg_path))
        print('device-tree="%s" sim=%s timeout=%.0fs logdir=%s'
              % (self.model_raw, self.sim, self.timeout, self.logdir))
        print('--- %s ---' % description)
        sys.stdout.flush()

    def elapsed(self):
        return time.time() - self.t_start

    def remaining(self):
        return self.timeout - self.elapsed()

    def expired(self):
        return self.remaining() <= 0.0

    def check_deadline(self, what=''):
        if self.expired():
            print('TIMEOUT after %.0fs%s' % (self.elapsed(), (' during ' + what) if what else ''))
            return True
        return False

    def note_missing(self, name, why='no message within the wait window'):
        entry = {'name': name, 'why': why}
        if entry not in self.missing:
            self.missing.append(entry)
        print('  missing: %s (%s)' % (name, why))

    def confirm(self, prompt):
        if self.auto:
            print('%s [--yes]' % prompt)
            return True
        try:
            input('%s  press Enter ' % prompt)
        except (EOFError, KeyboardInterrupt):
            print('\naborted at the prompt')
            return False
        return True

    def path(self, name):
        return os.path.join(self.logdir, name)


def filtered_odom_names(topics):
    names = []
    for key in ('odom_filtered', 'odom_filtered_alt'):
        name = (topics or {}).get(key)
        if key == 'odom_filtered' and not name:
            name = '/odometry/filtered'
        if name and name not in names:
            names.append(name)
    return tuple(names)


def pick_odom_topic(node, topics):
    wanted = filtered_odom_names(topics)
    found = find_topic_of_type(node, 'nav_msgs/msg/Odometry', wanted)
    if found in wanted:
        return found, wanted
    return (topics or {}).get('odom', '/odom'), wanted


def find_topic_of_type(node, type_name, prefer=()):
    try:
        names = dict(node.get_topic_names_and_types())
    except Exception:
        return None
    hits = []
    for topic, types in names.items():
        if type_name not in types:
            continue
        try:
            if node.count_publishers(topic) < 1:
                continue
        except Exception:
            pass
        hits.append(topic)
    if not hits:
        return None
    for want in prefer:
        if want in hits:
            return want
    return sorted(hits, key=len)[0]


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def mean(xs):
    xs = [x for x in xs if x is not None and math.isfinite(x)]
    return sum(xs) / len(xs) if xs else float('nan')


def median(xs):
    xs = sorted(x for x in xs if x is not None and math.isfinite(x))
    if not xs:
        return float('nan')
    n = len(xs)
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


def fmt(x, nd=3):
    if x is None:
        return 'n/a'
    try:
        if not math.isfinite(x):
            return 'n/a'
    except TypeError:
        return str(x)
    return ('%.' + str(nd) + 'f') % x
