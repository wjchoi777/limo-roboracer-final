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
            'ekf': 'LIMO_EKF_PARAMS', 'urdf': 'LIMO_URDF'}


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
