import os

DRIVER_LAUNCH_PRO = (
    ('limo_base', ('launch/limo_base_ackerman.launch.py',
                   'launch/limo_base_ackermann.launch.py')),
    ('limo_bringup', ('launch/limo_base_ackerman.launch.py',
                      'launch/limo_base_ackermann.launch.py')),
    ('wego', ('launch/limo_base_ackerman.launch.py',)),
)
DRIVER_LAUNCH_LIMO1 = (
    ('limo_base', ('launch/limo_base.launch.py',)),
    ('limo_bringup', ('launch/limo_base.launch.py',)),
    ('wego', ('launch/limo_base.launch.py',)),
)
DRIVER_LAUNCH = {'PRO': DRIVER_LAUNCH_PRO, 'LIMO1': DRIVER_LAUNCH_LIMO1}
LIDAR_LAUNCH = (
    ('limo_bringup', ('launch/limo_lidar.launch.py', 'launch/open_ydlidar_launch.py',
                      'launch/ydlidar.launch.py')),
    ('ydlidar_ros2_driver', ('launch/ydlidar_launch.py', 'launch/ydlidar.launch.py',
                             'launch/ydlidar_launch_view.py')),
    ('wego', ('launch/ydlidar_launch.py', 'launch/lidar_launch.py')),
)
YDLIDAR_PARAMS = (
    ('ydlidar_ros2_driver', ('params/ydlidar.yaml', 'params/ydlidar_ros2_driver.yaml',
                             'params/X2.yaml', 'params/X4.yaml', 'params/TG.yaml',
                             'params/G4.yaml')),
    ('limo_bringup', ('param/ydlidar.yaml', 'params/ydlidar.yaml', 'param/lidar.yaml',
                      'param/ydlidar_x2.yaml')),
    ('wego', ('param/ydlidar.yaml', 'params/ydlidar.yaml')),
)
YDLIDAR_NODE = ('ydlidar_ros2_driver', 'ydlidar_ros2_driver_node')
EKF_PARAMS = (
    ('robot_localization', ('params/limo_ekf.yaml', 'params/ekf.yaml', 'config/ekf.yaml')),
    ('wego', ('param/ekf.yaml', 'config/ekf.yaml', 'params/ekf.yaml',
              'params/limo_ekf.yaml')),
    ('limo_bringup', ('param/ekf.yaml', 'config/ekf.yaml', 'param/ekf_params.yaml')),
    ('limo_base', ('param/ekf.yaml', 'config/ekf.yaml')),
)
URDF_XACRO = (
    ('limo_description', ('urdf/limo_ackerman.xacro', 'urdf/limo_ackermann.xacro',
                          'urdf/limo_four_diff.xacro', 'urdf/limo.xacro')),
    ('limo_car', ('gazebo/ackermann_with_sensor.xacro',)),
)
URDF_REPO = {'LIMO1': (('real', 'launch', 'urdf', 'limo_nocam.xacro'),)}
ENV_KEYS = {'driver': 'LIMO_DRIVER_LAUNCH', 'lidar': 'LIMO_LIDAR_LAUNCH',
            'ekf': 'LIMO_EKF_PARAMS', 'urdf': 'LIMO_URDF',
            'lidar_params': 'LIMO_LIDAR_PARAMS'}


def resolve(kind, candidates, share_lookup, env=None, exists=os.path.isfile, first=()):
    env = os.environ if env is None else env
    override = env.get(ENV_KEYS[kind])
    if override:
        if exists(override):
            return {'kind': kind, 'path': override, 'package': None, 'source': 'env'}
        return {'kind': kind, 'path': None, 'package': None, 'source': 'env',
                'why': '%s=%s does not exist' % (ENV_KEYS[kind], override),
                'tried': [override]}
    tried = []
    for path in first:
        tried.append(path)
        if exists(path):
            return {'kind': kind, 'path': path, 'package': None, 'source': 'repo'}
    for package, names in candidates:
        try:
            share = share_lookup(package)
        except Exception:
            tried.append('%s (package not installed)' % package)
            continue
        for name in names:
            path = os.path.join(share, name)
            tried.append(path)
            if exists(path):
                return {'kind': kind, 'path': path, 'package': package, 'source': 'share'}
    return {'kind': kind, 'path': None, 'package': None, 'source': 'search',
            'why': 'none of the known %s files exists on this robot' % kind,
            'tried': tried}


def next_step(found):
    kind, env_key = found['kind'], ENV_KEYS[found['kind']]
    where = {'driver': 'ros2 pkg prefix limo_base',
             'lidar': 'ros2 pkg list | grep -i ydlidar',
             'ekf': 'ros2 pkg prefix robot_localization '
                    '(the class file is share/robot_localization/params/limo_ekf.yaml)',
             'urdf': 'ros2 pkg prefix limo_description'}[kind]
    return ('%s: not found. next step: locate the class file (%s) and start this launch '
            'with %s=<full path>'
            % (kind, where, env_key))


def driver_candidates(model):
    return DRIVER_LAUNCH.get(model, DRIVER_LAUNCH_PRO)


def urdf_first(model, repo):
    return tuple(os.path.join(repo, *parts) for parts in URDF_REPO.get(model, ()))


def needs_relay(cfg):
    return bool(((cfg or {}).get('bridge') or {}).get('enable', True))


def static_tf_args(cfg, parent='base_link', child='laser_link'):
    body = (cfg or {}).get('body') or {}
    x = float(body.get('lidar_x_m', 0.103))
    z = float(body.get('lidar_z_m', -0.034))
    return ['%.4f' % x, '0', '%.4f' % z, '0', '0', '0', parent, child]


def summary(found_list):
    lines = []
    for f in found_list:
        if f['path']:
            if f['source'] == 'share':
                note = ''
            elif f['source'] == 'repo':
                note = ' (저장소 파일, 카메라 없음)'
            else:
                note = ' (from %s)' % ENV_KEYS[f['kind']]
            lines.append('  %-7s %s%s' % (f['kind'], f['path'], note))
        else:
            lines.append('  %-7s MISSING - %s' % (f['kind'], f.get('why', '')))
    return lines


def ydlidar_spec(cfg):
    """The scan the repo config asks the driver for, in the driver's own units."""
    import math
    lid = (cfg or {}).get('lidar') or {}
    inc = float(lid.get('angle_increment_rad', 0.0))
    beams = int(lid.get('beams', 0))
    rate = float(lid.get('rate_hz', 0.0))
    if inc <= 0.0 or beams <= 0 or rate <= 0.0:
        return {}
    half = round(abs(math.degrees(float(lid.get('angle_min_rad', 0.0)))), 1)
    per_rev = 2.0 * math.pi / inc
    spec = {'angle_min': -half, 'angle_max': half,
            'frequency': round(rate, 1),
            'sample_rate': int(round(per_rev * rate / 1000.0)),
            'range_min': float(lid.get('range_min_m', 0.05)),
            'range_max': float(lid.get('range_max_m', 12.0))}
    for key, value in (lid.get('driver') or {}).items():
        spec[key] = value
    return spec


def read_params(path, loader=None):
    """The robot's params file, read only, as (node name, flat parameter dict)."""
    if loader is None:
        import yaml
        loader = yaml.safe_load
    with open(path) as fh:
        data = loader(fh.read()) or {}
    if not isinstance(data, dict):
        return None, {}
    for name, body in data.items():
        if isinstance(body, dict) and isinstance(body.get('ros__parameters'), dict):
            return str(name), dict(body['ros__parameters'])
    return None, dict(data)


def merge_params(base, spec):
    out = dict(base)
    out.update(spec)
    return out


def params_diff(base, spec):
    out = []
    for key in sorted(spec):
        if key not in base:
            out.append('%s %s (로봇 파일에 없음)' % (key, spec[key]))
        elif str(base[key]) != str(spec[key]):
            out.append('%s %s (로봇 %s)' % (key, spec[key], base[key]))
    return out


def write_params(path, node, params, dumper=None):
    if dumper is None:
        import yaml
        dumper = yaml.safe_dump
    body = dumper({node: {'ros__parameters': params}}, default_flow_style=False,
                  sort_keys=True, allow_unicode=True)
    with open(path, 'w') as fh:
        fh.write(body)
    return path


def lidar_banner_line(applied_path, diff, node=None, why=None):
    if not applied_path:
        return ('WARNING 라이다 각도/주기/거리를 우리 값으로 지정하지 못했다 (%s): 로봇 launch 를 '
                '그대로 쓴다 — 스캔이 설정과 다를 수 있다' % (why or 'params 파일을 찾지 못했다'))
    if not diff:
        return '라이다 params 가 우리 설정과 같다 (%s)' % applied_path
    return ('라이다 params 를 우리 설정으로 지정했다 (%s%s): %s'
            % (applied_path, '' if node is None else ', node %s' % node, ', '.join(diff)))
