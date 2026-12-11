"""Run the class world, Nav2 and its saved RViz view."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    costmap_share = FindPackageShare('10_costmap')
    default_map = PathJoinSubstitution([costmap_share, 'maps', 'custom_world.yaml'])
    default_params = PathJoinSubstitution([costmap_share, 'config', 'nav2_params.yaml'])
    rviz_config = PathJoinSubstitution([costmap_share, 'rviz', 'class_navigation.rviz'])
    tree_dir = PathJoinSubstitution([costmap_share, 'behavior_trees'])
    recovery_params = RewrittenYaml(
        source_file=default_params,
        param_rewrites={
            'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml':
                PathJoinSubstitution([tree_dir, 'nav_to.xml']),
            'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml':
                PathJoinSubstitution([tree_dir, 'nav_thru.xml']),
        },
    )
    params_file = IfElseSubstitution(
        LaunchConfiguration('use_class_recovery'),
        if_value=recovery_params,
        else_value=default_params,
    )

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('9_navigation'), 'launch', 'my_nav_world.launch.py',
        ])),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            costmap_share, 'launch', 'nav_bringup_costmap.launch.py',
        ])),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': params_file,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items(),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map, description='Map YAML to load'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz2'),
        DeclareLaunchArgument(
            'use_class_recovery', default_value='false',
            description='Use the optional recovery trees for the class exercise',
        ),
        world,
        navigation,
        rviz,
    ])
