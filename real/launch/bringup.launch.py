import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bringup_parts as bp
import limo_ops as lo

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, SetLaunchConfiguration)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context, *a, **k):
    repo = lo.find_repo()
    model, model_raw = lo.detect_model(repo)
    cfg_path = lo.config_path(repo, model)
    import yaml
    with open(cfg_path) as fh:
        cfg = yaml.safe_load(fh) or {}
    relay = bp.needs_relay(cfg)
    with_lidar = lo.truthy(LaunchConfiguration('lidar').perform(context))
    with_ekf = lo.truthy(LaunchConfiguration('ekf').perform(context))
    with_urdf = lo.truthy(LaunchConfiguration('urdf').perform(context))
    with_driver = lo.truthy(LaunchConfiguration('driver').perform(context))

    wanted = []
    if with_driver:
        wanted.append(('driver', bp.driver_candidates(model)))
    if with_lidar:
        wanted.append(('lidar', bp.LIDAR_LAUNCH))
        wanted.append(('lidar_params', bp.YDLIDAR_PARAMS))
    if with_ekf:
        wanted.append(('ekf', bp.EKF_PARAMS))
    if with_urdf:
        wanted.append(('urdf', bp.URDF_XACRO))
    found = [bp.resolve(kind, cands, get_package_share_directory,
                        first=bp.urdf_first(model, repo) if kind == 'urdf' else ())
             for kind, cands in wanted]
    missing = [f for f in found if not f['path'] and f['kind'] != 'lidar_params']
    lidar_plan = _lidar_params_plan(repo, cfg, found) if with_lidar else None

    cmd_vel = (cfg.get('topics') or {}).get('cmd_vel', '/cmd_vel')
    ack_cmd = (cfg.get('topics') or {}).get('ack_cmd', '/limo/ack_cmd')
    actions = [LogInfo(msg=lo.banner(
        ['우리 bringup — 드라이버 + 라이다 + EKF + URDF/TF, 카메라 없음',
         '기종: %s (device-tree "%s")' % (model, model_raw),
         '설정: %s' % cfg_path,
         ('중계: %s -> %s' % (cmd_vel, ack_cmd)) if relay
         else '중계 없음 — 드라이버가 %s Twist 를 직접 받는다' % cmd_vel,
         '리모컨은 꺼져 있어야 control_mode 1 로 명령을 받는다.']
        + bp.summary([f for f in found if f['kind'] != 'lidar_params'])
        + ([lidar_plan['line']] if lidar_plan else [])))]
    if missing:
        actions.append(LogInfo(msg=lo.banner(
            ['bringup 을 시작하지 않는다 — 찾지 못한 구성이 %d 개 있다.' % len(missing)]
            + [bp.next_step(f) for f in missing])))
        return actions

    by_kind = {f['kind']: f for f in found}
    description = None
    if with_urdf:
        try:
            description = _xacro(by_kind['urdf']['path'])
        except Exception as exc:
            actions.append(LogInfo(msg=lo.banner([
                'URDF 를 읽지 못했다: %s' % exc,
                'base_link -> laser_link static TF 로 대신한다 (주행에 필요한 TF 는 그대로).'])))
    if description is not None:
        actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                            name='robot_state_publisher', output='screen',
                            parameters=[{'robot_description': description}]))
        actions.append(Node(package='joint_state_publisher', executable='joint_state_publisher',
                            name='joint_state_publisher', output='screen'))
    else:
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher',
                            name='base_link_to_laser', output='screen',
                            arguments=bp.static_tf_args(cfg)))
    if with_lidar:
        if lidar_plan and lidar_plan['params_path']:
            actions.append(Node(package=bp.YDLIDAR_NODE[0], executable=bp.YDLIDAR_NODE[1],
                                name=lidar_plan['node'], output='screen',
                                parameters=[lidar_plan['params_path']]))
        else:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(by_kind['lidar']['path'])))
    if with_driver:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(by_kind['driver']['path'])))
    if with_ekf:
        actions.append(Node(package='robot_localization', executable='ekf_node',
                            name='ekf_filter_node_odom', output='screen',
                            parameters=[by_kind['ekf']['path']]))
    if relay:
        actions.append(ExecuteProcess(
            cmd=[sys.executable, '-u', lo.script(repo, 'real', 'race', 'ack_bridge.py'),
                 '--config', cfg_path],
            cwd=repo, output='screen', name='twist_to_ack'))
    actions.append(LogInfo(msg=lo.banner([
        '다음 행동: 우리 컨테이너에서 주행 launch 를 띄운다.',
        '차 상태는 주행 노드가 기동할 때 스스로 보고 이상하면 출발을 거부한다.',
        '컨테이너는 이 bringup 과 토픽만 공유한다(도커 명령은 sudo).'])))
    return actions


def _lidar_params_plan(repo, cfg, found):
    spec = bp.ydlidar_spec(cfg)
    base_found = next((f for f in found if f['kind'] == 'lidar_params'), None)
    launch_found = next((f for f in found if f['kind'] == 'lidar'), None)
    if launch_found is not None and launch_found.get('source') == 'env':
        return {'params_path': None, 'node': None,
                'line': bp.lidar_banner_line(None, [], why='%s 로 지정한 launch 를 그대로 쓴다'
                                             % bp.ENV_KEYS['lidar'])}
    if not spec:
        return {'params_path': None, 'node': None,
                'line': bp.lidar_banner_line(None, [], why='설정에 lidar 블록이 없다')}
    if base_found is None or not base_found['path']:
        return {'params_path': None, 'node': None,
                'line': bp.lidar_banner_line(
                    None, [], why=(base_found or {}).get('why', 'params 파일을 찾지 못했다'))}
    try:
        node, base = bp.read_params(base_found['path'])
        node = node or bp.YDLIDAR_NODE[1]
        out = os.path.join(lo.logdir(repo), 'ydlidar_params.yaml')
        bp.write_params(out, node, bp.merge_params(base, spec))
    except Exception as exc:
        return {'params_path': None, 'node': None,
                'line': bp.lidar_banner_line(None, [], why='%s: %s'
                                             % (type(exc).__name__, exc))}
    return {'params_path': out, 'node': node,
            'line': bp.lidar_banner_line(out, bp.params_diff(base, spec), node)}


def _xacro(path):
    import subprocess
    if path.endswith('.xacro'):
        out = subprocess.run(['xacro', path], capture_output=True, text=True, timeout=120)
        if out.returncode != 0:
            raise RuntimeError('xacro failed on %s: %s' % (path, out.stderr.strip()))
        return out.stdout
    with open(path) as fh:
        return fh.read()


def generate_launch_description():
    return LaunchDescription([
        SetLaunchConfiguration('sigterm_timeout', '20'),
        SetLaunchConfiguration('sigkill_timeout', '40'),
        DeclareLaunchArgument('driver', default_value='true',
                              description='PRO: limo_ackerman_base + relay, '
                                          'LIMO1: limo_base (Twist /cmd_vel directly)'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('ekf', default_value='true'),
        DeclareLaunchArgument('urdf', default_value='true',
                              description='false: only a base_link -> laser_link static TF'),
        OpaqueFunction(function=setup)])
