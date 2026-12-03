from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='encoder_interface',
            executable='encoder_node',
            name='encoder_interface',
            output='screen',
            parameters=[{
                'wheel_names': ['wheel_left', 'wheel_right'],
                'ticks_per_rev': 1024.0,
                'publish_rate_hz': 50.0,
                'driver_type': 'simulated',
            }],
        ),
    ])
