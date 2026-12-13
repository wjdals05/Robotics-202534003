"""Install the launch file and the five pubsub executables."""

from setuptools import find_packages, setup

package_name = '1_pubsub'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    # ros2 launch는 설치된 share 폴더를 찾는다. 런치가 참조하는 파일도 함께 설치한다.
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/my_location.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='edu45',
    maintainer_email='wjdals05@gachon.ac.kr',
    description='ROS 2 topic and keyboard location exercises',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    # ros2 run에서 쓰는 이름을 실제 파이썬 모듈의 main 함수와 연결한다.
    entry_points={
        'console_scripts': [
            'talker = 1_pubsub.talker:main',
            'listener = 1_pubsub.listener:main',
            'publisher = 1_pubsub.publisher:main',
            'processor = 1_pubsub.processor:main',
            'subscriber = 1_pubsub.subscriber:main',
        ],
    },
)
