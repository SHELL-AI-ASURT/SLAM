# System architecture

`shell_slam` takes measurements from a ZED 2i stereo camera (with IMU), a Velodyne 3D LiDAR and wheel encoders, and exposes localisation and mapping to the navigation stack. This is the target design; only wheel encoder input and wheel odometry exist so far.

## Hardware

| Component | Role | Integration |
|---|---|---|
| ZED 2i | RGB, depth, visual odometry, IMU | Official ZED ROS 2 Wrapper |
| Velodyne LiDAR | 3D point clouds, LiDAR odometry, mapping | Official `velodyne` ROS 2 driver |
| Wheel encoders | Wheel speed, dead reckoning | Custom `rclpy` node |

The ZED IMU is consumed only through the wrapper's `sensor_msgs/Imu` topic. There is no separate IMU driver; any bias estimation or filtering is a downstream node.

## Layers

Layers communicate only through ROS 2 topics, services or TF2.

1. **Hardware interface:** vendor drivers, reused where possible.
2. **Sensor data processing:** validation, timestamps, filtering, point-cloud downsampling, image preprocessing, normalisation (`rclpy`).
3. **Calibration and synchronisation:** intrinsics, extrinsics, static transforms, `message_filters`, time synchronisation.
4. **Odometry:** independent wheel, visual, LiDAR and IMU-based estimates.
5. **Sensor fusion:** Error-State Kalman Filter proposed (`robot_localization` or custom). Factor graphs are a phase-2 candidate.
6. **SLAM and mapping:** candidates are RTAB-Map, LIO-SAM, FAST-LIO2, Cartographer and ORB-SLAM3.
7. **Localisation:** fused and map-based pose, drift monitoring, failure detection, recovery.
8. **Perception and navigation interface:** pose, local map, obstacles, confidence.

Note: `robot_localization` provides EKF and UKF filters, not an ESKF, so choosing an ESKF implies a custom or different implementation.

## Workflow

```mermaid
flowchart TD
  A[1 Acquisition] --> B[2 Validation]
  B -->|invalid data| L[Logging and diagnostics]
  B --> C[3 Preprocessing] --> D[4 Odometry] --> E[5 Fusion] --> F[6 SLAM and mapping] --> G[7 Localisation]
  G --> H[8 Navigation interface]
  G -.->|failure| R[Recovery handler]
```

| Stage | Input | Output | Responsibility |
|---|---|---|---|
| 1 Acquisition | hardware | raw topics | vendor drivers |
| 2 Validation | raw topics | validated topics | drop stale or NaN data |
| 3 Preprocessing | validated | cleaned | filtering, downsampling |
| 4 Odometry | cleaned | per-source odometry | independent estimators |
| 5 Fusion | all odometry | fused `odom→base_link` | ESKF |
| 6 SLAM | fused odometry and clouds | map | backend |
| 7 Localisation | map and fused odometry | `map→base_link` pose | pose and health |
| 8 Interface | pose and map | navigation topics | publish/subscribe contract |

## Measurement sources (proposed)

| Source | Topic | Frame | Approximate rate |
|---|---|---|---|
| ZED IMU | `/zed/zed_node/imu/data` | `zed_imu_link` | 400 Hz |
| ZED visual odometry | `/zed/zed_node/odom` | `odom` | 30 Hz |
| Wheel odometry | `/wheel/odom` | `odom` | 50 Hz |
| LiDAR odometry | `/lidar/odom` | `odom` | 10 Hz |

## Topics (proposed, to be confirmed at hardware bring-up)

| Topic | Type |
|---|---|
| `/zed/zed_node/rgb/image_rect_color` | `sensor_msgs/Image` |
| `/zed/zed_node/depth/depth_registered` | `sensor_msgs/Image` |
| `/zed/zed_node/imu/data` | `sensor_msgs/Imu` |
| `/zed/zed_node/odom` | `nav_msgs/Odometry` |
| `/velodyne_points` | `sensor_msgs/PointCloud2` |
| `/wheel/joint_states` | `sensor_msgs/JointState` |
| `/wheel/odom` | `nav_msgs/Odometry` |
| `/lidar/odom` | `nav_msgs/Odometry` |
| `/slam/odometry/filtered` | `nav_msgs/Odometry` |
| `/slam/pose` | `geometry_msgs/PoseWithCovarianceStamped` |
| `/localization/pose` | `geometry_msgs/PoseWithCovarianceStamped` |
| `/localization/health` | `std_msgs/String` (proposed) |
| `/map` | `nav_msgs/OccupancyGrid` |
| `/perception/obstacles` | `visualization_msgs/MarkerArray` (proposed) |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` |
