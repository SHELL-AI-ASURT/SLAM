import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    config_file = os.path.join(
        get_package_share_directory('stereo_frontend'),
        'config',
        'rgbd_odometry.yaml'
    )

    rgbd_odometry = Node(
        package='rtabmap_odom',
        executable='rgbd_odometry',
        name='rgbd_odometry',
        output='screen',

        parameters=[config_file],

        remappings=[
            ('rgb/image', '/camera/rgb/image'),
            ('depth/image', '/camera/depth/image'),
            ('rgb/camera_info', '/camera/camera_info'),
            ('odom', '/visual_odom'),
        ]
    )

    visual_keyframe_node = Node(
        package='stereo_frontend',
        executable='visual_keyframe_node',
        name='visual_keyframe_node',
        output='screen',

        parameters=[
            {'use_sim_time': True}
        ]
    )

    return LaunchDescription([
        rgbd_odometry,
        visual_keyframe_node
    ])
