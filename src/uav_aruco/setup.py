import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'uav_aruco'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='duhun',
    maintainer_email='dhsecretid@gmail.com',
    description='메인 PC ArUco 마커 검출 + 거리 표시 디버그 이미지 발행 패키지',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'aruco_detector_node = uav_aruco.aruco_detector_node:main',
        ],
    },
)
