import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    config_file = os.path.join(
        get_package_share_directory('stereo_frontend'),
        'config',
        'stereo_odometry.yaml'
    )

    stereo_odometry = Node(
        package='rtabmap_odom',
        executable='stereo_odometry',
        name='stereo_odometry',
        output='screen',

        parameters=[config_file],

        remappings=[
            ('left/image_rect', '/left/image_rect'),
            ('right/image_rect', '/right/image_rect'),
            ('left/camera_info', '/left/camera_info'),
            ('right/camera_info', '/right/camera_info'),
            ('odom', '/visual_odom')
        ]
    )

    return LaunchDescription([
        stereo_odometry
    ])
