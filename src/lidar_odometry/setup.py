import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'lidar_odometry'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lidar_odometry',
    maintainer_email='maintainer@example.com',
    description='LiDAR scan-matching odometry ROS 2 package',
    license='TODO',
    entry_points={
        'console_scripts': [
            'lidar_odom_node = lidar_odometry.lidar_odom_node:main',
        ],
    },
)
