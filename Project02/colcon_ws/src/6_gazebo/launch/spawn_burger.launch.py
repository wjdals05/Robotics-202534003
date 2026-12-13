"""Spawn the stock Burger and bridge its Gazebo topics."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration('gazebo_world_name')
    # 월드 전용 시계를 ROS의 /clock으로 연결해야 use_sim_time을 켠 노드들의 시간이 흐른다.
    clock_topic = ['/world/', world, '/clock']
    model_path = PathJoinSubstitution([
        FindPackageShare('turtlebot3_gazebo'), 'models', 'turtlebot3_burger', 'model.sdf',
    ])
    bridge_params = PathJoinSubstitution([
        FindPackageShare('6_gazebo'), 'config', 'turtlebot3_burger_bridge.yaml',
    ])
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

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
        DeclareLaunchArgument('gazebo_world_name', default_value='dqn'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.5'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        start_gazebo_ros_spawner_cmd,
        topics_bridge,
        clock_bridge,
    ])
