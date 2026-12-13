#!/usr/bin/env python3
# Copyright 2019 ROBOTIS CO., LTD.
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
from shlex import quote
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def start_world(context):
    world = LaunchConfiguration('world').perform(context)
    if not Path(world).is_file():
        raise FileNotFoundError(f'Gazebo world not found: {world}')

    world_element = ElementTree.parse(world).find('./world')
    if world_element is None or not world_element.get('name'):
        raise ValueError(f'Expected a named SDF world in {world}')
    # SDF 안의 월드 이름은 파일 이름과 다를 수 있다. 이 이름으로 로봇 생성 서비스와 시계 토픽을 찾는다.
    world_name = world_element.get('name')
    gz_launch = PathJoinSubstitution([
        FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py',
    ])
    gui = IfCondition(LaunchConfiguration('gui'))
    # 물리 서버는 항상 띄우고 gui 설정에 따라 화면을 별도 프로세스로 연다.
    gz_args = '-r -s -v2 '
    if not gui.evaluate(context):
        gz_args += '--headless-rendering '

    return [
        SetLaunchConfiguration('gazebo_world_name', world_name),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={
                'gz_args': gz_args + quote(world),
                'on_exit_shutdown': 'true',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': '-g -v2', 'on_exit_shutdown': 'true'}.items(),
            condition=gui,
        ),
    ]


def generate_launch_description():
    turtlebot3_share = Path(get_package_share_directory('turtlebot3_gazebo'))
    robot_description = (turtlebot3_share / 'urdf' / 'turtlebot3_burger.urdf').read_text(
        encoding='utf-8',
    )
    spawn_package = LaunchConfiguration('spawn_package')

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution([
                FindPackageShare('6_gazebo'), 'worlds', 'custom_world.world',
            ]),
        ),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.5'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('spawn_package', default_value='6_gazebo'),
        DeclareLaunchArgument('spawn_launch', default_value='spawn_burger.launch.py'),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(turtlebot3_share / 'models')),
        OpaqueFunction(function=start_world),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'robot_description': robot_description,
            }],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare(spawn_package), 'launch', LaunchConfiguration('spawn_launch'),
            ])),
            launch_arguments={
                'x_pose': LaunchConfiguration('x_pose'),
                'y_pose': LaunchConfiguration('y_pose'),
                'yaw': LaunchConfiguration('yaw'),
            }.items(),
        ),
    ])
