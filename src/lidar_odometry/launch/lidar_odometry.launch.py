from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='lidar_odometry',
            executable='lidar_odom_node',
            name='lidar_odometry',
            output='screen',
            parameters=[{
                'input_topic': '/scan/points',
                'output_topic': '/lidar_odom',
                'odom_frame': 'odom',
                'sensor_frame': 'velodyne_link',
                'min_range': 0.5,
                'max_range': 60.0,
                'voxel_size': 0.3,
                'max_corr_dist': 1.0,
                'min_fitness': 0.3,
                'use_sim_time': True,
            }],
        ),
    ])