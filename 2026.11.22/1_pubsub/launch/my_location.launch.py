"""Launch the keyboard location exercise."""

from os import environ
from shutil import which

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Start the coordinate nodes and open a keyboard terminal when available."""
    # 키보드 입력에는 별도 터미널이 필요하다. 화면이 없으면 processor와 subscriber만 띄운다.
    display = environ.get('DISPLAY') or environ.get('WAYLAND_DISPLAY')
    keyboard_default = 'true' if display and which('gnome-terminal') else 'false'
    return LaunchDescription([
        DeclareLaunchArgument(
            'keyboard', default_value=keyboard_default,
            description='Open a GNOME Terminal for keyboard input',
        ),
        Node(package='1_pubsub', executable='processor', output='screen'),
        Node(package='1_pubsub', executable='subscriber', output='screen'),
        Node(
            package='1_pubsub',
            executable='publisher',
            prefix='gnome-terminal --wait --',
            condition=IfCondition(LaunchConfiguration('keyboard')),
        ),
    ])
