import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from math import sqrt, atan2, sin, cos

import gtsam
import numpy as np


class SLAMBackend(Node):

    def __init__(self):
        super().__init__('slam_backend')

        self.subscription = self.create_subscription(
            Odometry,
            '/slam/odometry/filtered',
            self.odom_callback,
            10
        )

        self.path_publisher = self.create_publisher(
            Path,
            '/optimized_path',
            10
        )

        self.original_path_publisher = self.create_publisher(
            Path,
            '/original_path',
            10
        )

        # Keyframe management
        self.keyframes = []
        self.keyframe_covariances = []
        self.keyframe_timestamps = []
        self.last_keyframe = None
        self.keyframe_distance = 0.5

        # GTSAM graph
        self.graph = gtsam.NonlinearFactorGraph()
        self.initial_estimates = gtsam.Values()
        self.optimized_estimates = gtsam.Values()

        # Noise models
        self.prior_noise = gtsam.noiseModel.Diagonal.Sigmas(
            np.array([0.01, 0.01, 0.01])
        )

        self.odom_noise = gtsam.noiseModel.Diagonal.Sigmas(
            np.array([0.1, 0.1, 0.05])
        )

        self.loop_noise = gtsam.noiseModel.Diagonal.Sigmas(
            np.array([0.05, 0.05, 0.02])
        )

        self.get_logger().info('SLAM Backend started')

    def publish_original_path(self):

        path = Path()

        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'

        for original_pose in self.keyframes:

            pose = PoseStamped()

            pose.header = path.header

            pose.pose.position.x = original_pose.x()
            pose.pose.position.y = original_pose.y()
            pose.pose.position.z = 0.0

            theta = original_pose.theta()

            pose.pose.orientation.z = sin(theta / 2)
            pose.pose.orientation.w = cos(theta / 2)

            path.poses.append(pose)

        self.original_path_publisher.publish(path)

    def odom_callback(self, msg):

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Convert quaternion orientation to yaw
        q = msg.pose.pose.orientation

        theta = atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

        # Extract 2D pose covariance
        covariance_6d = np.array(
            msg.pose.covariance
        ).reshape(6, 6)

        covariance_2d = covariance_6d[
            np.ix_([0, 1, 5], [0, 1, 5])
        ]

        # Extract measurement timestamp
        timestamp = msg.header.stamp

        # Create GTSAM pose
        pose = gtsam.Pose2(x, y, theta)

        # First keyframe
        if self.last_keyframe is None:
            self.save_keyframe(pose, covariance_2d, timestamp)
            return

        # Distance from previous keyframe
        dx = x - self.last_keyframe.x()
        dy = y - self.last_keyframe.y()

        distance = sqrt(dx**2 + dy**2)

        if distance >= self.keyframe_distance:
            self.save_keyframe(pose, covariance_2d, timestamp)

    def calculate_relative_covariance(
        self, previous_pose, current_pose,
        previous_covariance, current_covariance):

        theta = previous_pose.theta()

        dx = current_pose.x() - previous_pose.x()
        dy = current_pose.y() - previous_pose.y()

        c = cos(theta)
        s = sin(theta)

        # Jacobian with respect to previous pose
        J1 = np.array([
            [-c, -s, -s*dx + c*dy],
            [ s, -c, -c*dx - s*dy],
            [ 0,  0, -1]
        ])

        # Jacobian with respect to current pose
        J2 = np.array([
            [ c, s, 0],
            [-s, c, 0],
            [ 0, 0, 1]
        ])

        # Approximate relative covariance
        relative_covariance = (
            J1 @ previous_covariance @ J1.T
            + J2 @ current_covariance @ J2.T
        )

        # Convert covariance to GTSAM local error coordinates
        relative_theta = (
            current_pose.theta() - previous_pose.theta()
        )

        cr = cos(relative_theta)
        sr = sin(relative_theta)

        T = np.array([
            [ cr, sr, 0],
            [-sr, cr, 0],
            [  0,  0, 1]
        ])

        relative_covariance = T @ relative_covariance @ T.T

        # Ensure numerical symmetry
        relative_covariance = (
            relative_covariance + relative_covariance.T
        ) / 2.0

        # Prevent singular covariance matrices
        relative_covariance += np.eye(3) * 1e-6

        return relative_covariance

    def save_keyframe(self, pose, covariance, timestamp):

        keyframe_id = len(self.keyframes)

        # Save keyframe information
        self.keyframes.append(pose)
        self.keyframe_covariances.append(covariance)
        self.keyframe_timestamps.append(timestamp)

        # Add initial pose estimate
        self.initial_estimates.insert(keyframe_id, pose)

        if keyframe_id == 0:

            # Add prior factor
            self.graph.add(
                gtsam.PriorFactorPose2(
                    keyframe_id,
                    pose,
                    self.prior_noise
                )
            )

        else:

            # Calculate relative transformation
            relative_pose = self.last_keyframe.between(pose)

            # Retrieve previous keyframe covariance
            previous_covariance = self.keyframe_covariances[
                keyframe_id - 1
            ]

            # Calculate relative motion covariance
            relative_covariance = self.calculate_relative_covariance(
                self.last_keyframe,
                pose,
                previous_covariance,
                covariance
            )

            # Validate covariance and create dynamic noise model
            if (
                np.all(np.isfinite(relative_covariance))
                and np.all(
                    np.linalg.eigvalsh(relative_covariance) > 0
                )
            ):

                odom_noise = gtsam.noiseModel.Gaussian.Covariance(
                    relative_covariance
                )

            else:

                self.get_logger().warn(
                    'Invalid relative covariance. Using default noise.'
                )

                odom_noise = self.odom_noise

            # Add odometry factor
            self.graph.add(
                gtsam.BetweenFactorPose2(
                    keyframe_id - 1,
                    keyframe_id,
                    relative_pose,
                    odom_noise
                )
            )

        self.last_keyframe = pose

        self.get_logger().info(
            f'Keyframe {keyframe_id}: '
            f'x={pose.x():.2f}, '
            f'y={pose.y():.2f}, '
            f'theta={pose.theta():.2f}'
        )

        self.get_logger().info(
            f'Graph: {self.initial_estimates.size()} poses, '
            f'{self.graph.size()} factors'
        )

        self.publish_original_path()

        if len(self.keyframes) >= 2:
            self.optimize_graph()

    def optimize_graph(self):

        optimizer = gtsam.LevenbergMarquardtOptimizer(
            self.graph,
            self.initial_estimates
        )

        self.optimized_estimates = optimizer.optimize()

        self.publish_optimized_path()

        self.get_logger().info(
            f'Published optimized path with '
            f'{len(self.keyframes)} poses'
        )

    def add_loop_closure(
        self, previous_id, current_id, relative_pose):

        self.graph.add(
            gtsam.BetweenFactorPose2(
                previous_id,
                current_id,
                relative_pose,
                self.loop_noise
            )
        )

        self.get_logger().info(
            f'Loop closure added between '
            f'keyframes {previous_id} and {current_id}'
        )

        self.get_logger().info(
            f'Graph now contains {self.graph.size()} factors'
        )

    def publish_optimized_path(self):

        path = Path()

        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'

        for i in range(len(self.keyframes)):

            optimized_pose = self.optimized_estimates.atPose2(i)

            pose = PoseStamped()

            pose.header = path.header

            pose.pose.position.x = optimized_pose.x()
            pose.pose.position.y = optimized_pose.y()
            pose.pose.position.z = 0.0

            theta = optimized_pose.theta()

            pose.pose.orientation.z = sin(theta / 2)
            pose.pose.orientation.w = cos(theta / 2)

            path.poses.append(pose)

        self.path_publisher.publish(path)


def main(args=None):

    rclpy.init(args=args)

    node = SLAMBackend()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()