#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    limo_share = get_package_share_directory("limo_car")

    default_map_yaml = "/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml"
    race_rviz = os.path.join(limo_share, "rviz", "race.rviz")

    map_yaml = LaunchConfiguration("map_yaml")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    max_speed = LaunchConfiguration("max_speed")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(limo_share, "launch", "roboracer_sim.launch.py")
        ),
        launch_arguments={
            "spawn_x": spawn_x,
            "spawn_y": spawn_y,
            "spawn_yaw": spawn_yaw,
            "rviz_config": race_rviz,
        }.items(),
    )

    race_node = Node(
        package="limo_car",
        executable="race_node.py",
        name="race_node",
        output="screen",
        parameters=[{
            "map_yaml": map_yaml,
            "max_speed": max_speed,
            "use_sim_time": True,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("map_yaml", default_value=default_map_yaml),
        DeclareLaunchArgument("spawn_x", default_value="-0.2"),
        DeclareLaunchArgument("spawn_y", default_value="0.80"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.3491"),
        DeclareLaunchArgument("max_speed", default_value="0.35"),
        sim,
        TimerAction(period=6.0, actions=[race_node]),
    ])
