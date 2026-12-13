from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    bt_share = FindPackageShare('11_bt')
    costmap_share = FindPackageShare('10_costmap')
    use_sim_time = LaunchConfiguration('use_sim_time')
    tree_dir = PathJoinSubstitution([bt_share, 'behavior_trees', 'edit'])
    # 설치 위치에서 편집본 XML 경로를 구한다. 한 목표와 경유지 주행은 각각 별도의 트리를 사용한다.
    params_file = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={
            'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml':
                PathJoinSubstitution([tree_dir, 'nav_to.xml']),
            'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml':
                PathJoinSubstitution([tree_dir, 'nav_thru.xml']),
        },
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=PathJoinSubstitution([costmap_share, 'maps', 'custom_world.yaml']),
        ),
        DeclareLaunchArgument(
            'params_file', default_value=PathJoinSubstitution([bt_share, 'config', 'nav2_params.yaml']),
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                costmap_share, 'launch', 'nav_bringup_costmap.launch.py',
            ])),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': params_file,
                'use_sim_time': use_sim_time,
                'autostart': LaunchConfiguration('autostart'),
            }.items(),
        ),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', PathJoinSubstitution([costmap_share, 'rviz', 'class_navigation.rviz'])],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
