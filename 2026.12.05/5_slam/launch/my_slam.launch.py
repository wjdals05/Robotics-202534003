from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Gazebo의 /clock을 기준으로 SLAM과 RViz를 동기화한다. 자동 주행을 켤 때만 회피 노드가 속도를 낸다.
    return LaunchDescription([
        DeclareLaunchArgument('drive', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('6_gazebo'), 'launch', 'my_world.launch.py',
            ])),
            launch_arguments={
                'world': PathJoinSubstitution([
                    FindPackageShare('turtlebot3_gazebo'), 'worlds', 'turtlebot3_world.world',
                ]),
                'gui': LaunchConfiguration('gui'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py',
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
            condition=IfCondition(LaunchConfiguration('drive')),
            output='screen',
        ),
    ])
