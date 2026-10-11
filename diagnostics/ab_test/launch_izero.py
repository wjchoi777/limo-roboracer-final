#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    limo_share = get_package_share_directory("limo_car")
    gazebo_share = get_package_share_directory("gazebo_ros")
    world = os.path.join(limo_share, "worlds", "roboracer", "ifac_roboracer.world")

    xacro_file = "/tmp/ackermann_ab_test/wrapper_izero.xacro"
    robot_description_config = xacro.process_file(xacro_file)
    params = {"robot_description": robot_description_config.toxml(), "use_sim_time": True}

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        arguments=["--ros-args", "--log-level", "error"],
        output="screen",
        parameters=[params],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_share, "launch", "gazebo.launch.py")),
        launch_arguments={"world": world, "verbose": "false"}.items(),
    )

    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic", "robot_description",
            "-entity", "limo",
            "-x", "0.0", "-y", "1.0", "-z", "0.15", "-Y", "0.0",
            "-timeout", "60",
            "--ros-args", "--log-level", "error",
        ],
        output="screen",
    )

    return LaunchDescription([
        robot_state_publisher,
        gazebo,
        TimerAction(period=2.0, actions=[spawn]),
    ])
