from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Python Encoder Interface (Hardware/Simulated)
        Node(
            package='encoder_interface',
            executable='encoder_node', # Replace with actual name from Step 2
            name='encoder_interface',
            output='screen'
        ),
        
        # 2. Python Wheel Odometry (Math)
        Node(
            package='wheel_odometry',
            executable='wheel_odometry_node', # Replace with actual name from Step 2
            name='wheel_odometry',
            output='screen'
        ),
        
        # 3. C++ Sensor Fusion (EKF)
        Node(
            package='slam_sensor_fusion',
            executable='sensor_fusion_node',
            name='sensor_fusion',
            output='screen'
        ),
        
        # 4. Stereo Frontend
        Node(
            package='stereo_frontend',
            executable='visual_keyframe_node', 
            name='stereo_frontend',
            output='screen'
        ),
        
        # 5. SLAM Backend
        Node(
            package='slam_backend',
            executable='slam_backend_node',
            name='slam_backend',
            output='screen'
        ),

                # 6. LiDAR Odometry
        Node(
            package='lidar_odometry',
            executable='lidar_odom_node', # Replace with actual name
            name='lidar_odometry',
            output='screen'
        ),
                # 7. SLAM Mapper
        Node(
            package='slam_mapper',
            executable='slam_mapper_node', # Replace with actual name
            name='slam_mapper',
            output='screen'
        )
    ])