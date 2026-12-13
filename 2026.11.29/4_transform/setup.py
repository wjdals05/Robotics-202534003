from setuptools import find_packages, setup

package_name = '4_transform'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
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
                'tf_dynamic = 4_transform.tf_dynamic:main',
                'tf_listener = 4_transform.tf_listener:main',
                'tf_mapping = 4_transform.tf_mapping:main',
                'tf_static = 4_transform.tf_static:main',
                'lidar_mapper = 4_transform.lidar_mapper:main',
        ],
    },
)
