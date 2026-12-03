from setuptools import find_packages, setup

package_name = 'encoder_interface'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            ['launch/encoder.launch.py']),
        ('share/' + package_name + '/config',
            ['config/encoder_defaults.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shell SLAM Team',
    maintainer_email='team@example.com',
    description='Wheel encoder interface node for shell_slam',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'encoder_node = encoder_interface.encoder_node:main',
        ],
    },
)
