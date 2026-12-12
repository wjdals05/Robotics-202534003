#!/usr/bin/env python3
# Copyright 2019 ROBOTIS CO., LTD.
# SPDX-License-Identifier: Apache-2.0

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gazebo_share = FindPackageShare('6_gazebo')
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution([gazebo_share, 'worlds', 'custom_world.world']),
        ),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.5'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                gazebo_share, 'launch', 'my_world.launch.py',
            ])),
            launch_arguments={
                'spawn_package': '9_navigation',
                'spawn_launch': 'spawn_my_burger_edit.launch.py',
                'world': LaunchConfiguration('world'),
                'gui': LaunchConfiguration('gui'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'x_pose': LaunchConfiguration('x_pose'),
                'y_pose': LaunchConfiguration('y_pose'),
                'yaw': LaunchConfiguration('yaw'),
            }.items(),
        ),
    ])
