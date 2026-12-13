#!/usr/bin/env python3
# Copyright 2019 ROBOTIS CO., LTD.
# SPDX-License-Identifier: Apache-2.0

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 6번 월드 실행 절차를 공유하고 로봇 생성 런치만 교체해 센서 노이즈와 브리지 설정을 바꾼다.
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('6_gazebo'), 'launch', 'my_world.launch.py',
            ])),
            launch_arguments={
                'spawn_package': '8_custom_config',
                'spawn_launch': 'spawn_my_burger.launch.py',
            }.items(),
        ),
    ])
