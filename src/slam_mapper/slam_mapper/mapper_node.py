"""ROS 2 Humble node for 2D occupancy grid mapping."""

from math import atan2
from typing import Optional

from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg, Odometry
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from tf2_ros import Buffer, TransformException, TransformListener

from slam_mapper.occupancy_grid import OccupancyGrid, OccupancyGridConfig
from slam_mapper.scan_processor import ScanConfig, pointcloud_to_2d_scan


def sanitize_frame_id(frame_id: str) -> str:
    """Strip leading '/' (handles Gazebo's /velodyne_link quirk)."""
    return frame_id.lstrip('/')


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract 2D planar yaw (rad) from a quaternion."""
    return atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SlamMapperNode(Node):
    """Subscribes to LiDAR + fused odometry and publishes a 2D OccupancyGrid on /map."""

    def __init__(self) -> None:
        super().__init__('slam_mapper_node')

        # 1. Declare ROS parameters (overridden by config/mapper_params.yaml)
        self.declare_parameter('pointcloud_topic', '/scan/points')
        self.declare_parameter('odom_topic', '/slam/odometry/filtered')
        self.declare_parameter('map_topic', '/map')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('fallback_sensor_offset', [-0.207889, 0.0, 0.924414])

        self.declare_parameter('grid_resolution', 0.10)
        self.declare_parameter('grid_width', 2000)
        self.declare_parameter('grid_height', 2000)
        self.declare_parameter('grid_origin_x', -100.0)
        self.declare_parameter('grid_origin_y', -100.0)
        self.declare_parameter('p_occ', 0.70)
        self.declare_parameter('p_free', 0.40)
        self.declare_parameter('log_odds_min', -4.0)
        self.declare_parameter('log_odds_max', 4.0)

        self.declare_parameter('z_min', 0.25)
        self.declare_parameter('z_max', 1.85)
        self.declare_parameter('min_range', 0.80)
        self.declare_parameter('max_range', 30.0)
        self.declare_parameter('free_range', 15.0)
        self.declare_parameter('num_angular_bins', 360)
        self.declare_parameter('map_publish_rate_hz', 2.0)

        # 2. Read parameters & initialize core modules
        cloud_topic = self.get_parameter('pointcloud_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        map_topic = self.get_parameter('map_topic').value

        self.map_frame = sanitize_frame_id(self.get_parameter('map_frame').value)
        self.base_frame = sanitize_frame_id(self.get_parameter('base_frame').value)
        offset = self.get_parameter('fallback_sensor_offset').value
        self.fallback_offset = (float(offset[0]), float(offset[1]), float(offset[2]))

        self.scan_cfg = ScanConfig(
            z_min=float(self.get_parameter('z_min').value),
            z_max=float(self.get_parameter('z_max').value),
            min_range=float(self.get_parameter('min_range').value),
            max_range=float(self.get_parameter('max_range').value),
            num_bins=int(self.get_parameter('num_angular_bins').value),
        )

        grid_cfg = OccupancyGridConfig(
            width=int(self.get_parameter('grid_width').value),
            height=int(self.get_parameter('grid_height').value),
            resolution=float(self.get_parameter('grid_resolution').value),
            origin_x=float(self.get_parameter('grid_origin_x').value),
            origin_y=float(self.get_parameter('grid_origin_y').value),
            p_occ=float(self.get_parameter('p_occ').value),
            p_free=float(self.get_parameter('p_free').value),
            log_ods_max=float(self.get_parameter('log_odds_max').value),
            logs_ods_min=float(self.get_parameter('log_odds_min').value),
        )
        self.grid = OccupancyGrid(grid_cfg)
        self.free_range = float(self.get_parameter('free_range').value)

        # 3. Runtime state
        self.latest_pose: Optional[tuple[float, float, float]] = None
        self.map_dirty = False
        self.has_published_first_map = False

        # 4. TF2 listener for base_link <- velodyne_link extrinsics
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 5. /map publisher with TRANSIENT_LOCAL QoS (Nav2 & RViz2 standard)
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_pub = self.create_publisher(OccupancyGridMsg, map_topic, map_qos)

        # 6. Subscribers & publish timer
        self.create_subscription(Odometry, odom_topic, self.odom_callback, 20)
        self.create_subscription(PointCloud2, cloud_topic, self.cloud_callback, 5)

        rate_hz = max(0.1, float(self.get_parameter('map_publish_rate_hz').value))
        self.create_timer(1.0 / rate_hz, self.publish_map)

        self.get_logger().info(
            f'SlamMapperNode started: {cloud_topic} + {odom_topic} -> {map_topic} '
            f'({grid_cfg.width}x{grid_cfg.height} @ {grid_cfg.resolution} m/cell)'
        )

    def odom_callback(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.latest_pose = (float(p.x), float(p.y), yaw)

    def lookup_sensor_offset(self, sensor_frame: str) -> tuple[float, float, float]:
        clean_frame = sanitize_frame_id(sensor_frame)
        if not clean_frame or clean_frame == self.base_frame:
            return (0.0, 0.0, 0.0)
        try:
            tf = self.tf_buffer.lookup_transform(
                self.base_frame,
                clean_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.05),
            )
            t = tf.transform.translation
            return (float(t.x), float(t.y), float(t.z))
        except TransformException:
            return self.fallback_offset

    def cloud_callback(self, msg: PointCloud2) -> None:
        if self.latest_pose is None:
            return

        pose_x, pose_y, pose_theta = self.latest_pose
        offset = self.lookup_sensor_offset(msg.header.frame_id)

        raw = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if raw.size == 0:
            return
        points = np.column_stack((raw['x'], raw['y'], raw['z'])).astype(np.float32, copy=False)

        angles, ranges = pointcloud_to_2d_scan(points, self.scan_cfg, offset)
        self.grid.integrate_scan(
            pose_x, pose_y, pose_theta, angles, ranges, self.scan_cfg.max_range, self.free_range
        )
        self.map_dirty = True
        if not self.has_published_first_map:
            self.publish_map()

    def publish_map(self) -> None:
        if not self.map_dirty:
            return

        cfg = self.grid.cfg
        now = self.get_clock().now().to_msg()

        msg = OccupancyGridMsg()
        msg.header.stamp = now
        msg.header.frame_id = self.map_frame

        msg.info.map_load_time = now
        msg.info.resolution = cfg.resolution
        msg.info.width = cfg.width
        msg.info.height = cfg.height
        msg.info.origin.position.x = cfg.origin_x
        msg.info.origin.position.y = cfg.origin_y
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0

        msg.data.frombytes(self.grid.to_ros_data().tobytes())
        self.map_pub.publish(msg)
        self.map_dirty = False
        self.has_published_first_map = True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SlamMapperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
