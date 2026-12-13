#!/usr/bin/env python3
# tngur0114/Robotics-202534102의 Project #3 코드를 현재 패키지 경로에 맞게 수정하였다.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

try:
    # Jazzy naming used by the successful Project #2 launch file.
    from launch_ros.actions import PushROSNamespace as PushNamespace
except ImportError:
    # Humble uses this spelling.
    from launch_ros.actions import PushRosNamespace as PushNamespace


def generate_launch_description():
    # 5번 실물 로봇의 설정과 구분해서 Burger 전용 지도와 주행 설정을 읽는다.
    share = get_package_share_directory('final_project')
    nav2_launch_dir = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch'
    )

    namespace = LaunchConfiguration('namespace')
    use_namespace = LaunchConfiguration('use_namespace')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    nav_to_bt_xml = LaunchConfiguration('nav_to_bt_xml')
    nav_thru_bt_xml = LaunchConfiguration('nav_thru_bt_xml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')

    # 단일 목표와 경유지 주행에 각각 다른 BT를 적용한다.
    bt_params_file = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml':
                nav_to_bt_xml,
            'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml':
                nav_thru_bt_xml,
        },
        convert_types=True,
    )
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=bt_params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    bringup_group = GroupAction([
        PushNamespace(
            condition=IfCondition(use_namespace), namespace=namespace
        ),
        Node(
            condition=IfCondition(use_composition),
            name='nav2_container',
            package='rclcpp_components',
            executable='component_container_isolated',
            parameters=[configured_params, {'autostart': autostart}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_launch_dir, 'localization_launch.py')
            ),
            launch_arguments={
                'namespace': namespace,
                'map': map_yaml,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'params_file': bt_params_file,
                'use_composition': use_composition,
                'container_name': 'nav2_container',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_launch_dir, 'navigation_launch.py')
            ),
            launch_arguments={
                'namespace': namespace,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'params_file': bt_params_file,
                'use_composition': use_composition,
                'container_name': 'nav2_container',
            }.items(),
        ),
    ])

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_namespace', default_value='false'),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'narrow_map.yaml'),
                              description='Absolute narrow_map.yaml path'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'narrow_gate_footprint.yaml'),
                              description='Absolute Nav2 YAML path'),
        DeclareLaunchArgument('nav_to_bt_xml', default_value=os.path.join(share, 'behavior_trees', 'nav_to.xml'),
                              description='Absolute nav_to.xml path'),
        DeclareLaunchArgument('nav_thru_bt_xml', default_value=os.path.join(share, 'behavior_trees', 'nav_thru.xml'),
                              description='Absolute nav_thru.xml path'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        # Nav2's child launches use PythonExpression(['not ', use_composition]).
        DeclareLaunchArgument('use_composition', default_value='False',
                              choices=['True', 'False']),
        bringup_group,
    ])
