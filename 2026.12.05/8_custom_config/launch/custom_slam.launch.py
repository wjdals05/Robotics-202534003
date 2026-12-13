from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 바퀴 오도메트리와 IMU를 EKF로 합친다. odom → base_footprint는 EKF가, map → odom은 SLAM이 맡는다.
    package_share = FindPackageShare('8_custom_config')
    return LaunchDescription([
        DeclareLaunchArgument('drive', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument(
            'ekf_params_file',
            default_value=PathJoinSubstitution([package_share, 'config', 'ekf.yaml']),
        ),
        DeclareLaunchArgument(
            'world', default_value=PathJoinSubstitution([
                FindPackageShare('6_gazebo'), 'worlds', 'custom_world.world',
            ]),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                package_share, 'launch', 'my_world_edit.launch.py',
            ])),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'gui': LaunchConfiguration('gui'),
            }.items(),
        ),
        Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            parameters=[LaunchConfiguration('ekf_params_file'), {'use_sim_time': True}],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                package_share, 'launch', 'online_async_custom.launch.py',
            ])),
            launch_arguments={'use_sim_time': 'true'}.items(),
        ),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', PathJoinSubstitution([
                FindPackageShare('5_slam'), 'rviz', 'mapping.rviz',
            ])],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
        Node(
            package='3_LiDAR', executable='simple_escape',
            parameters=[{'use_sim_time': True}],
            remappings=[('/odom', '/odometry/filtered')],
            condition=IfCondition(LaunchConfiguration('drive')),
            output='screen',
        ),
    ])
