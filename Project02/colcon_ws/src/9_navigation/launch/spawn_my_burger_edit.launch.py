# Copyright 2019 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('9_navigation')
    world = LaunchConfiguration('gazebo_world_name')
    # 여기서는 Nav2가 발행하는 Twist를 받는다. SLAM 실습의 TwistStamped와 토픽 이름이 같아도 타입은 다르다.
    clock_topic = ['/world/', world, '/clock']
    model_folder = 'turtlebot3_burger'
    model_path = os.path.join(package_share, 'models', model_folder, 'model.sdf')

    # Launch configuration variables specific to simulation
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')

    # Declare the launch arguments
    declare_x_position_cmd = DeclareLaunchArgument(
        'x_pose', default_value='0.0',
        description='X coordinate of the robot in the Gazebo world')

    declare_y_position_cmd = DeclareLaunchArgument(
        'y_pose', default_value='0.0',
        description='Y coordinate of the robot in the Gazebo world')

    # -x, -y는 월드 좌표(m), -Y는 수직축 주위의 초기 회전각(rad)이다.
    start_gazebo_ros_spawner_cmd = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', world,
            '-name', 'burger',
            '-file', model_path,
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.01',
            '-Y', LaunchConfiguration('yaw'),
        ],
        output='screen',
    )

    bridge_params = os.path.join(
        package_share,
        'config',
        f'{model_folder}_bridge.yaml',
    )

    # In Jazzy, a bridge added by a CLI argument can prevent loading config_file.
    topics_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gazebo_topics_bridge',
        parameters=[{'config_file': bridge_params}],
        output='screen',
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gazebo_clock_bridge',
        arguments=[[*clock_topic, '@rosgraph_msgs/msg/Clock[gz.msgs.Clock']],
        remappings=[(clock_topic, '/clock')],
        output='screen',
    )

    return LaunchDescription([
        declare_x_position_cmd,
        declare_y_position_cmd,
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('gazebo_world_name', default_value='dqn'),
        start_gazebo_ros_spawner_cmd,
        topics_bridge,
        clock_bridge,
    ])
