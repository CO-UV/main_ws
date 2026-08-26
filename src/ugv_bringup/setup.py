from glob import glob

from setuptools import find_packages, setup

package_name = 'ugv_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='autonav009',
    maintainer_email='jskim010903@inha.edu',
    description='Nav2 global path planning and pure-pursuit path following for the UGV.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pure_pursuit = ugv_bringup.pure_pursuit:main',
            'global_path_requester = ugv_bringup.global_path_requester:main',
        ],
    },
)
