from glob import glob

from setuptools import setup

package_name = 'final_project'
share = 'share/' + package_name
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (share + '/launch', glob('launch/*.launch.py')),
        (share + '/config', glob('config/*')),
        # Gazebo와 RViz가 현재 작업 디렉터리에 의존하지 않도록 패키지와 함께 설치한다.
        (share + '/worlds', glob('worlds/*.world')),
        (share + '/rviz', glob('rviz/*.rviz')),
        (share + '/maps', glob('maps/narrow_map.*')),
        (share + '/behavior_trees', glob('behavior_trees/*.xml')),
        (share + '/models/turtlebot3_burger', ['models/turtlebot3_burger/model.sdf']),
        (share + '/urdf', glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': [
        'simple_escape = final_project.simple_escape:main',
        'simple_escape_fixed = final_project.simple_escape_fixed:main',
        'odom_dynamic_tf = final_project.odom_dynamic_tf:main',
    ]},
)
