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
    cfg = lo.config_path(repo)
    sim = lo.truthy(LaunchConfiguration('sim').perform(context))
    skip_motion = lo.truthy(LaunchConfiguration('skip_motion').perform(context))
    speed = LaunchConfiguration('speed').perform(context).strip()
    logdir = lo.logdir(repo)
    cmd = [sys.executable, '-u', lo.script(repo, 'real', 'diag', 'first_checkup.py'),
           '--config', cfg, '--logdir', logdir, '--speed', speed]
    if sim:
        cmd += ['--sim', '--yes']
    if skip_motion:
        cmd += ['--skip-motion']
    proc = ExecuteProcess(cmd=cmd, cwd=repo, output='screen', name='checkup')

    def on_exit(event, context):
        ok = event.returncode == 0
        return [LogInfo(msg=lo.banner([
            '처음 점검 %s (exit %s)' % ('PASS' if ok else 'FAIL', event.returncode),
            '기록: %s' % logdir,
            '다음 행동: %s' % ('ros2 launch real/launch/mapping.launch.py (매핑 동안만 리모컨을 켠다)'
                               if ok
                               else '위 요약의 FAIL 항목과 다음 행동을 처리한 뒤 다시 실행한다')])),
            EmitEvent(event=Shutdown(reason='checkup finished'))]

    return [LogInfo(msg=lo.banner([
        '처음 점검 launch — 바퀴를 받침대에 띄우고 비상정지 담당자를 세운 뒤 진행한다.',
        '먼저 호스트에서 우리 bringup 이 떠 있어야 한다(리모컨은 끈 상태).',
        '바퀴가 %s m/s 로 돈다. 차가 바닥에 있으면 Ctrl+C 를 누른다.' % speed,
        '점검 항목: /scan, base_link -> 라이다 TF, odom TF 중복, 주행 모드, 명령 모드,',
        '          /cmd_vel -> /limo/ack_cmd 중계, 전진·좌우 조향, 0 명령 정지.',
        '끝에 PASS/FAIL 요약이 나온다.'])),
        proc,
        RegisterEventHandler(OnProcessExit(target_action=proc, on_exit=on_exit))]


def generate_launch_description():
    return LaunchDescription([
        SetLaunchConfiguration('sigterm_timeout', '30'),
        SetLaunchConfiguration('sigkill_timeout', '60'),
        DeclareLaunchArgument('speed', default_value='0.2',
                              description='wheel speed for the stop check, m/s'),
        DeclareLaunchArgument('skip_motion', default_value='false',
                              description='sensors and TF only, no wheel motion'),
        DeclareLaunchArgument('sim', default_value='false',
                              description='Gazebo instead of the robot'),
        OpaqueFunction(function=setup)])
