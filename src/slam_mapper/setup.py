from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'slam_mapper'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='SLAM Team',
    maintainer_email='team@todo.todo',
    description='2D log-odds occupancy grid mapper for Shell Urban Concept SLAM pipeline.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mapper_node = slam_mapper.mapper_node:main',
        ],
    },
)
