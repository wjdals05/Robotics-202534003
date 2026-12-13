from setuptools import find_packages, setup

package_name = '6_gazebo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    # ros2 launch는 설치된 share 폴더를 찾는다. 런치가 참조하는 파일도 함께 설치한다.
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        ('share/' + package_name + '/config', ['config/turtlebot3_burger_bridge.yaml']),
        ('share/' + package_name + '/launch',
            ['launch/my_world.launch.py', 'launch/spawn_burger.launch.py']),
        ('share/' + package_name + '/worlds',
            ['worlds/custom_world.world', 'worlds/narrow_world.world']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='edu45',
    maintainer_email='wjdals05@gachon.ac.kr',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
)
