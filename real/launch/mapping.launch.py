import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import limo_ops as lo

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetLaunchConfiguration)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration


def setup(context, *a, **k):
    repo = lo.find_repo()
    map_name = LaunchConfiguration('map_name').perform(context)
    sim = lo.truthy(LaunchConfiguration('sim').perform(context))
    if not sim:
        lo.map_session(repo).request_mapping(lo.map_dir(repo, map_name))
    cfg = lo.config_path(repo)
    duration = LaunchConfiguration('duration').perform(context).strip()
    fast_path = lo.truthy(LaunchConfiguration('fast_path').perform(context))
    logdir = lo.logdir(repo)
    mdir = lo.map_dir(repo, map_name)

    cmd = [sys.executable, '-u', lo.script(repo, 'real', 'race', 'mapping_real.py')]
    cmd += lo.common_args(cfg, map_name, sim) + ['--logdir', logdir]
    if fast_path:
        cmd += ['--fast-precompute']
    if duration:
        cmd += ['--duration', duration]
    mapping = ExecuteProcess(cmd=cmd, cwd=repo, output='screen', name='mapping')

    def on_exit(event, context):
        got_map = os.path.isfile(os.path.join(mdir, 'map.yaml'))
        got_path = os.path.isfile(os.path.join(mdir, 'global_path.npz'))
        verdict, warnings = lo.path_verdict(logdir)
        if not sim and verdict == 'PASS':
            try:
                lo.map_session(repo).require_ready(mdir)
            except (OSError, ValueError, RuntimeError) as exc:
                verdict, warnings = 'FAIL', [str(exc)]
        if event.returncode == 0 and got_map and got_path and verdict == 'PASS':
            msg = ['PASS — 맵과 전역 경로가 만들어졌다.',
                   '맵: %s' % mdir,
                   '보고서: %s/mapping_real.md (폐합 오차와 경로 요약)' % logdir,
                   '다음 행동: ros2 launch real/launch/race.launch.py']
        elif event.returncode == 0 and got_map and got_path:
            msg = lo.verdict_lines(verdict, warnings, mdir, logdir)
        else:
            msg = ['FAIL — 맵 %s, 경로 %s (exit %s)'
                   % ('있음' if got_map else '없음', '있음' if got_path else '없음',
                      event.returncode),
                   '다음 행동: 폐합 오차가 크면 더 천천히 한 바퀴 다시 돈다.',
                   '          경로만 실패했으면 경로 계산만 다시 한다 —',
                   '          ros2 launch real/launch/mapping.launch.py path_only:=true']
        return [LogInfo(msg=lo.banner(msg)),
                EmitEvent(event=Shutdown(reason='mapping finished'))]

    return [LogInfo(msg=lo.banner([
        '매핑 launch — 맵 이름 %s%s' % (map_name, ', 빠른 경로 계산' if fast_path else ''),
        '리모컨으로 0.2~0.3 m/s 로 한 바퀴 돈다.',
        '한 바퀴가 끝나면 이 터미널에서 Ctrl+C 를 한 번만 누른다.',
        '그 뒤 맵 저장과 경로 계산이 끝날 때까지(x86 11 s, Orin 35~55 s) 기다린다.',
        'Ctrl+C 를 두 번 누르면 경로 계산이 중간에 끊긴다.'])),
        mapping,
        RegisterEventHandler(OnProcessExit(target_action=mapping, on_exit=on_exit))]


def setup_path_only(context, *a, **k):
    repo = lo.find_repo()
    map_name = LaunchConfiguration('map_name').perform(context)
    sim = lo.truthy(LaunchConfiguration('sim').perform(context))
    if not sim:
        lo.map_session(repo).request_build(lo.map_dir(repo, map_name))
    cfg = lo.config_path(repo)
    fast_path = lo.truthy(LaunchConfiguration('fast_path').perform(context))
    logdir = lo.logdir(repo)
    cmd = [sys.executable, '-u', lo.script(repo, 'real', 'race', 'precompute_real.py')]
    cmd += lo.common_args(cfg, map_name, sim) + ['--logdir', logdir]
    if fast_path:
        cmd += ['--fast']
    proc = ExecuteProcess(cmd=cmd, cwd=repo, output='screen', name='path')

    def on_exit(event, context):
        verdict, warnings = lo.path_verdict(logdir)
        if event.returncode != 0:
            verdict = 'FAIL'
        if not sim and verdict == 'PASS':
            try:
                lo.map_session(repo).require_ready(lo.map_dir(repo, map_name))
            except (OSError, ValueError, RuntimeError) as exc:
                verdict, warnings = 'FAIL', [str(exc)]
        if verdict == 'PASS':
            msg = ['PASS — 경로 계산 exit %s' % event.returncode,
                   '보고서: %s/precompute_real.md' % logdir,
                   '다음 행동: ros2 launch real/launch/race.launch.py']
        else:
            msg = lo.verdict_lines(verdict, warnings, lo.map_dir(repo, map_name), logdir)
        return [LogInfo(msg=lo.banner(msg)),
                EmitEvent(event=Shutdown(reason='path finished'))]

    return [LogInfo(msg=lo.banner(['경로 계산만 다시 한다 — 맵 %s%s'
                                   % (map_name, ', 빠른 설정' if fast_path else '')])),
            proc,
            RegisterEventHandler(OnProcessExit(target_action=proc, on_exit=on_exit))]


def dispatch(context, *a, **k):
    if lo.truthy(LaunchConfiguration('path_only').perform(context)):
        return setup_path_only(context)
    return setup(context)


def generate_launch_description():
    return LaunchDescription([
        SetLaunchConfiguration('sigterm_timeout', '300'),
        SetLaunchConfiguration('sigkill_timeout', '360'),
        DeclareLaunchArgument('map_name', default_value='track',
                              description='map directory under real/race/maps'),
        DeclareLaunchArgument('fast_path', default_value='false',
                              description='fast path optimisation, seconds instead of minutes'),
        DeclareLaunchArgument('path_only', default_value='false',
                              description='skip mapping, rebuild the path from the saved map'),
        DeclareLaunchArgument('duration', default_value='',
                              description='stop mapping automatically after N seconds'),
        DeclareLaunchArgument('sim', default_value='false',
                              description='Gazebo instead of the robot'),
        OpaqueFunction(function=dispatch)])
