from glob import glob

from setuptools import setup

package_name = '11_bt'

setup(
    name=package_name,
    version='0.0.0',
    packages=[],
    extras_require={'test': ['pytest']},
    # ros2 launch는 설치된 share 폴더를 찾는다. 런치가 참조하는 파일도 함께 설치한다.
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/behavior_trees/original', glob('behavior_trees/original/*.xml')),
        ('share/' + package_name + '/behavior_trees/edit', glob('behavior_trees/edit/*.xml')),
    ],
    maintainer='edu45',
    maintainer_email='wjdals05@gachon.ac.kr',
    description='Custom Nav2 Behavior Tree for Project 02',
    license='Apache-2.0',
)
