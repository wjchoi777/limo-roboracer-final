#!/usr/bin/env python3
"""Simulator bring-up with the error injector in the loop.

Same Gazebo world, same robot, same twist adapter as roboracer_sim.launch.py.
The only differences are three plugin remappings (the clean outputs go to
/scan_raw, /odom_raw, /tf_raw), the twist adapter listening on
/cmd_vel_delayed, and fault_inject.py in between.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import xacro

HERE = os.path.dirname(os.path.abspath(__file__))

PATCHES = [
    ('<remapping>odom:=/odom</remapping>',
     '<remapping>odom:=/odom_raw</remapping><remapping>/tf:=/tf_raw</remapping>'),
    ('<remapping>~/out:=scan</remapping>', '<remapping>~/out:=scan_raw</remapping>'),
]


def patched_description():
    share = get_package_share_directory('limo_car')
    xml = xacro.process_file(os.path.join(share, 'gazebo',
                                          'ackermann_with_sensor.xacro')).toxml()
    for old, new in PATCHES:
        compact = old.replace('\n', '')
        if compact not in xml.replace('\n', ''):
            raise RuntimeError('robot model does not contain %r' % old)
        xml = xml.replace(old, new)
        if old in xml:
            raise RuntimeError('patch did not apply: %r' % old)
    return xml


def generate_launch_description():
    limo_share = get_package_share_directory('limo_car')
    gazebo_share = get_package_share_directory('gazebo_ros')
    default_world = os.path.join(limo_share, 'worlds', 'roboracer',
                                 'ifac_roboracer.world')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='1.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.15'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('fault_config', default_value=''),
        DeclareLaunchArgument('fault_seed', default_value='7'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             arguments=['--ros-args', '--log-level', 'error'], output='screen',
             parameters=[{'robot_description': patched_description(),
                          'use_sim_time': True}]),
        Node(package='limo_car', executable='ackermann_twist_adapter.py',
             parameters=[{'use_sim_time': True}], output='screen',
             remappings=[('/cmd_vel', '/cmd_vel_delayed')]),
        ExecuteProcess(output='screen',
                       cmd=['python3', '-u', os.path.join(HERE, 'fault_inject.py'),
                            '--config', LaunchConfiguration('fault_config'),
                            '--seed', LaunchConfiguration('fault_seed'),
                            '--ros-args', '-p', 'use_sim_time:=true']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world'),
                              'verbose': 'false'}.items()),
        TimerAction(period=2.0, actions=[
            Node(package='gazebo_ros', executable='spawn_entity.py',
                 arguments=['-topic', 'robot_description', '-entity', 'limo',
                            '-x', LaunchConfiguration('spawn_x'),
                            '-y', LaunchConfiguration('spawn_y'),
                            '-z', LaunchConfiguration('spawn_z'),
                            '-Y', LaunchConfiguration('spawn_yaw'),
                            '-timeout', '60',
                            '--ros-args', '--log-level', 'error'],
                 output='screen')]),
    ])
