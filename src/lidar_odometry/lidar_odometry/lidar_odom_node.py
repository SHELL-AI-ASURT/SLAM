"""ROS 2 wrapper for LiDAR scan-to-scan odometry."""

import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from . import scan_matching as sm


def rotation_matrix_to_quaternion(R):
    """Convert a 3x3 rotation matrix into a ROS quaternion (x, y, z, w)."""
    trace = np.trace(R)

    if trace > 0:
        s = 2.0 * np.sqrt(trace + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s

    return x, y, z, w


class LidarOdometryNode(Node):

    def __init__(self):
        super().__init__("lidar_odometry")

        self.declare_parameter("input_topic", "/scan/points")
        self.declare_parameter("output_topic", "/lidar_odom")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("sensor_frame", "velodyne_link")

        self.declare_parameter("min_range", 0.5)
        self.declare_parameter("max_range", 60.0)
        self.declare_parameter("voxel_size", 0.3)
        self.declare_parameter("max_corr_dist", 1.0)
        self.declare_parameter("min_fitness", 0.3)

        self.declare_parameter("pose_variance_x", 0.04)
        self.declare_parameter("pose_variance_y", 0.04)
        self.declare_parameter("pose_variance_yaw", 0.015)

        self.input_topic = self.get_parameter("input_topic").value
        self.output_topic = self.get_parameter("output_topic").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.sensor_frame = self.get_parameter("sensor_frame").value

        self.min_range = self.get_parameter("min_range").value
        self.max_range = self.get_parameter("max_range").value
        self.voxel_size = self.get_parameter("voxel_size").value
        self.max_corr_dist = self.get_parameter("max_corr_dist").value
        self.min_fitness = self.get_parameter("min_fitness").value

        self.pose_variance_x = self.get_parameter("pose_variance_x").value
        self.pose_variance_y = self.get_parameter("pose_variance_y").value
        self.pose_variance_yaw = self.get_parameter("pose_variance_yaw").value

        self.previous_cloud = None
        self.T_odom_current = np.eye(4)

        self.publisher = self.create_publisher(
            Odometry, self.output_topic, 10
        )

        self.subscription = self.create_subscription(
            PointCloud2,
            self.input_topic,
            self.pointcloud_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f"LiDAR odometry started: {self.input_topic} -> {self.output_topic}"
        )

    def pointcloud_callback(self, msg):
        try:
            cloud_data = point_cloud2.read_points(
                msg,
                field_names=("x", "y", "z"),
                skip_nans=True,
            )

            points = np.column_stack((
                cloud_data["x"],
                cloud_data["y"],
                cloud_data["z"],
            )).astype(np.float64)

            current_cloud = sm.preprocess(
                points,
                min_range=self.min_range,
                max_range=self.max_range,
                voxel_size=self.voxel_size,
            )

        except Exception as exc:
            self.get_logger().error(f"Point cloud conversion failed: {exc}")
            return

        if len(current_cloud.points) < 20:
            self.get_logger().warning("Not enough LiDAR points; skipping scan.")
            return

        # First scan establishes the initial pose.
        if self.previous_cloud is None:
            self.previous_cloud = current_cloud
            self.publish_odometry(msg.header.stamp)
            self.get_logger().info("First LiDAR scan received; pose initialized.")
            return

        try:
            T_prev_curr, fitness, rmse = sm.register(
                current_cloud,
                self.previous_cloud,
                max_corr_dist=self.max_corr_dist,
            )
        except Exception as exc:
            self.get_logger().error(f"ICP registration failed: {exc}")
            return

        if not np.isfinite(T_prev_curr).all():
            self.get_logger().warning("ICP returned a non-finite transformation.")
            return

        if fitness < self.min_fitness:
            self.get_logger().warning(
                f"Poor ICP match: fitness={fitness:.3f}; scan skipped."
            )
            return

        # Keep the accumulated pose planar: x, y and yaw.
        dx = T_prev_curr[0, 3]
        dy = T_prev_curr[1, 3]
        yaw = np.arctan2(
            T_prev_curr[1, 0],
            T_prev_curr[0, 0],
        )

        c, s = np.cos(yaw), np.sin(yaw)
        T_planar = np.eye(4)
        T_planar[:2, :2] = [[c, -s], [s, c]]
        T_planar[0, 3] = dx
        T_planar[1, 3] = dy

        self.T_odom_current = sm.accumulate(
            self.T_odom_current,
            T_planar,
        )

        self.previous_cloud = current_cloud

        self.publish_odometry(msg.header.stamp)

        self.get_logger().info(
            f"ICP fitness={fitness:.3f}, RMSE={rmse:.3f}, "
            f"position=({self.T_odom_current[0, 3]:.2f}, "
            f"{self.T_odom_current[1, 3]:.2f})"
        )

    def publish_odometry(self, stamp):
        msg = Odometry()

        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.sensor_frame

        T = self.T_odom_current

        msg.pose.pose.position.x = float(T[0, 3])
        msg.pose.pose.position.y = float(T[1, 3])
        msg.pose.pose.position.z = 0.0

        q = rotation_matrix_to_quaternion(T[:3, :3])
        (
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        ) = q

        # Pose covariance: x, y and yaw have nonzero uncertainty.
        msg.pose.covariance[0] = float(self.pose_variance_x)
        msg.pose.covariance[7] = float(self.pose_variance_y)
        msg.pose.covariance[35] = float(self.pose_variance_yaw)

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LidarOdometryNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
