from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='wheel_odometry',
            executable='wheel_odometry_node',
            name='wheel_odometry',
            output='screen',
            parameters=[{
                'wheel_radius': 0.10,
                'wheel_separation': 0.60,
                'publish_tf': False,
            }],
        ),
    ])
