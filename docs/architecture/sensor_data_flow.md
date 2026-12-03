# Sensor data flow

Target design. Preprocessing, synchronisation and fusion nodes shown here are not all implemented.

## ZED 2i (camera and IMU)

```mermaid
flowchart LR
  Z[ZED 2i] --> W[ZED ROS 2 Wrapper]
  W -->|nav_msgs/Odometry| V[visual_odometry consume] --> F[sensor fusion]
  W -->|sensor_msgs/Image| I[image_preprocess] --> T[time synchroniser]
  W -->|sensor_msgs/Imu| M[imu_preprocess] --> T
  T --> F
```

## Wheel encoders

```mermaid
flowchart LR
  E[Wheel encoders] --> N[encoder_interface] -->|sensor_msgs/JointState| P[wheel_preprocess] --> O[wheel_odometry] --> F[sensor fusion]
```

- **Acquisition:** counts or quadrature into the node.
- **Preprocessing:** unwrap, filter outliers, convert counts to rad/s and m/s.
- **Final use:** wheel `nav_msgs/Odometry` into the ESKF, with covariance inflated during slip.

The current code connects `encoder_interface` directly to `wheel_odometry`.

## Velodyne LiDAR

```mermaid
flowchart LR
  L[Velodyne] --> D[velodyne ROS 2 driver] -->|sensor_msgs/PointCloud2| P[pointcloud_preprocess]
  P --> T[time synchroniser] --> O[lidar_odometry] --> F[sensor fusion]
  P --> S[SLAM backend]
```

- **Acquisition:** raw packets from the driver to `PointCloud2`.
- **Preprocessing:** voxel downsampling, optional ground removal, region cropping, ring and point-time handling for motion compensation.
- **Final use:** LiDAR odometry into the ESKF; clouds into the SLAM backend.
