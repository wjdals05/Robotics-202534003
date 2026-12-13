from setuptools import setup

package_name = 'pubsub_intro'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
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
    # ros2 run에서 쓰는 이름을 실제 파이썬 모듈의 main 함수와 연결한다.
    entry_points={
        'console_scripts': [
            'talker = pubsub_intro.talker:main',
            'listener = pubsub_intro.listener:main'
        ],
    },
)
