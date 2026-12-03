from setuptools import find_packages, setup

package_name = 'wheel_odometry'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            ['launch/wheel_odometry.launch.py']),
        ('share/' + package_name + '/config',
            ['config/wheel_odometry.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shell SLAM Team',
    maintainer_email='team@example.com',
    description='Differential-drive wheel odometry for shell_slam',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wheel_odometry_node = wheel_odometry.wheel_odometry_node:main',
        ],
    },
)
