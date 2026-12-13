from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 공통 월드와 SLAM은 8번 런치를 재사용한다. 7번의 ekf.yaml을 넘겨 센서 융합 결과를 비교한다.
    return LaunchDescription([
        DeclareLaunchArgument('drive', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('8_custom_config'), 'launch', 'custom_slam.launch.py',
            ])),
            launch_arguments={
                'ekf_params_file': PathJoinSubstitution([
                    FindPackageShare('7_sensor_fusion'), 'config', 'ekf.yaml',
                ]),
                'world': PathJoinSubstitution([
                    FindPackageShare('turtlebot3_gazebo'), 'worlds', 'turtlebot3_world.world',
                ]),
                'drive': LaunchConfiguration('drive'),
                'rviz': LaunchConfiguration('rviz'),
                'gui': LaunchConfiguration('gui'),
            }.items(),
        ),
    ])
