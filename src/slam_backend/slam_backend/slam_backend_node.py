import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from math import sqrt, atan2, sin, cos

from slam_interfaces.msg import VisualKeyframe
from message_filters import Subscriber, ApproximateTimeSynchronizer

from slam_interfaces.msg import LidarKeyframe
from sensor_msgs_py import point_cloud2
from slam_backend.scan_context import (
    generate_scan_context,
    compare_scan_context
)
from slam_backend.lidar_registration import (
    preprocess,
    register
)

import gtsam
import numpy as np

import zlib
import struct
import cv2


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

        # Visual keyframe and fused odometry synchronization

        self.sync_odom_sub = Subscriber(
            self,
            Odometry,
            '/slam/odometry/filtered'
        )

        self.sync_visual_sub = Subscriber(
            self,
            VisualKeyframe,
            '/visual_keyframes'
        )

        self.sync = ApproximateTimeSynchronizer(
            [self.sync_visual_sub, self.sync_odom_sub],
            queue_size=100,
            slop=0.1
        )

        self.sync.registerCallback(self.synchronized_callback)

        self.feature_matcher = cv2.BFMatcher(
            cv2.NORM_HAMMING,
            crossCheck=False
        )

        self.match_ratio = 0.75

        self.descriptor_database = {}

        self.visual_keyframe_database = {}

        self.max_association_time = 0.1  # seconds

        self.visual_fused_poses = {}

        self.visual_graph_associations = {}
        self.visual_graph_offsets = {}

        self.added_loop_pairs = set()

        # Geometric verification parameters
        self.ransac_iterations = 300
        self.reprojection_threshold = 3.0  # pixels
        self.min_inliers = 30
        self.min_inlier_ratio = 0.5


        # Keyframe management
        self.keyframes = []
        self.keyframe_covariances = []
        self.keyframe_timestamps = []
        self.last_keyframe = None
        self.keyframe_distance = 0.5
        self.keyframe_rotation = np.radians(15)

        # GTSAM graph
        self.graph = gtsam.NonlinearFactorGraph()
        self.initial_estimates = gtsam.Values()
        self.optimized_estimates = gtsam.Values()

        # Loop closure candidate detection parameters
        self.min_keyframe_gap = 6
        self.min_loop_matches = 50
        self.max_loop_candidates = 3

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

        # LiDAR keyframe and fused odometry synchronization

        self.sync_lidar_sub = Subscriber(
            self,
            LidarKeyframe,
            '/lidar_keyframes'
        )

        self.sync_lidar_odom_sub = Subscriber(
            self,
            Odometry,
            '/slam/odometry/filtered'
        )

        self.lidar_sync = ApproximateTimeSynchronizer(
            [
                self.sync_lidar_sub,
                self.sync_lidar_odom_sub
            ],
            queue_size=100,
            slop=0.1
        )

        self.lidar_sync.registerCallback(
            self.synchronized_lidar_callback
        )

        # Store fused poses corresponding to LiDAR keyframes
        self.lidar_fused_poses = {}

        # LiDAR databases
        self.lidar_keyframe_database = {}
        self.lidar_pointcloud_database = {}

        # Scan Context parameters
        self.sc_num_rings = 20
        self.sc_num_sectors = 60
        self.sc_max_radius = 15.0
        self.sc_lidar_height = 1.0

        # LiDAR descriptor database
        self.lidar_descriptor_database = {}

        # LiDAR loop candidate detection
        self.lidar_min_keyframe_gap = 10
        self.lidar_min_similarity = 0.85
        self.lidar_max_candidates = 3

        # LiDAR ICP parameters
        self.lidar_voxel_size = 0.3
        self.lidar_max_corr_dist = 0.5
        self.lidar_min_fitness = 0.70
        self.lidar_max_rmse = 0.15

        # LiDAR graph associations
        self.lidar_graph_associations = {}
        self.lidar_graph_offsets = {}

        self.lidar_max_association_time = 1.5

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

        delta_theta = theta - self.last_keyframe.theta()

        rotation = abs(atan2(sin(delta_theta), cos(delta_theta)))

        if (distance >= self.keyframe_distance or
                rotation >= self.keyframe_rotation):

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


    def visual_keyframe_callback(self, msg):

        keyframe_id = msg.keyframe_id

        num_features = len(msg.features.key_points)
        num_points = len(msg.features.points)

        try:
            descriptors = self.decompress_descriptors(
                msg.features.descriptors
            )

        except (ValueError, zlib.error, struct.error) as e:
            self.get_logger().warn(
                f'Descriptor decompression failed: {e}'
            )
            return

        # Check feature correspondence
        if descriptors.shape[0] != num_features:
            self.get_logger().warn(
                'Descriptor count does not match feature count'
            )
            return

        if num_points != num_features:
            self.get_logger().warn(
                '3D point count does not match feature count'
            )
            return

        # Store the visual keyframe
        self.visual_keyframe_database[keyframe_id] = msg

        # Store decompressed descriptors
        self.descriptor_database[keyframe_id] = descriptors

        self.associate_graph_keyframe(keyframe_id)

        self.get_logger().info(
            f'Visual Keyframe {keyframe_id} | '
            f'Features={num_features} | '
            f'Descriptor shape={descriptors.shape} | '
            f'Data type={descriptors.dtype}'
        )

        # Search for potential loop closures
        candidates = self.detect_loop_candidates(keyframe_id)

        for candidate in candidates:

            previous_id = candidate['previous_id']
            current_id = candidate['current_id']

            result = self.geometric_verification(
                previous_id,
                current_id,
                candidate['matches']
            )

            if result is None:
                self.get_logger().info(
                    f'Loop rejected: KF {previous_id} <-> KF {current_id}'
                )
                continue

            R = result['rotation']
            t = result['translation']

            dx = t[0]
            dy = t[1]
            dtheta = atan2(R[1, 0], R[0, 0])

            self.get_logger().info(
                f'Loop verified: KF {previous_id} <-> KF {current_id} | '
                f'Inliers={result["num_inliers"]} | '
                f'Ratio={result["inlier_ratio"]:.2%}'
            )

            self.get_logger().info(
                f'dx={dx:.3f} m, '
                f'dy={dy:.3f} m, '
                f'dtheta={np.degrees(dtheta):.2f} deg'
            )

            if self.add_visual_loop_closure(
                previous_id,
                current_id,
                dx,
                dy,
                dtheta
            ):
                break

    def lidar_keyframe_callback(self, msg):

        keyframe_id = msg.keyframe_id

        # Convert PointCloud2 to NumPy array
        raw_points = point_cloud2.read_points(
            msg.point_cloud,
            field_names=('x', 'y', 'z'),
            skip_nans=True
        )

        points = np.column_stack((
            raw_points['x'],
            raw_points['y'],
            raw_points['z']
        )).astype(np.float64)

        # Remove invalid points
        points = points[np.isfinite(points).all(axis=1)]

        # Reject empty point clouds
        if len(points) == 0:
            self.get_logger().warn(
                f'Empty LiDAR keyframe {keyframe_id}'
            )
            return

        # Store complete keyframe message
        self.lidar_keyframe_database[keyframe_id] = msg

        # Associate LiDAR keyframe with graph keyframe
        self.associate_lidar_graph_keyframe(keyframe_id)

        # Generate Scan Context descriptor
        descriptor = generate_scan_context(
            points,
            num_rings=self.sc_num_rings,
            num_sectors=self.sc_num_sectors,
            max_radius=self.sc_max_radius,
            lidar_height=self.sc_lidar_height
        )

        # Store descriptor
        self.lidar_descriptor_database[keyframe_id] = descriptor

        self.get_logger().info(
            f'Scan Context KF {keyframe_id} | '
            f'Shape: {descriptor.shape} | '
            f'Occupied cells: {np.count_nonzero(descriptor)} | '
            f'Descriptors stored: '
            f'{len(self.lidar_descriptor_database)}'
        )

        # Store point cloud
        self.lidar_pointcloud_database[keyframe_id] = points

        self.get_logger().info(
            f'LiDAR keyframe {keyframe_id} received | '
            f'Points: {len(points)} | '
            f'Shape: {points.shape} | '
            f'Database size: {len(self.lidar_keyframe_database)}'
        )

        # Detect potential LiDAR loop closures
        candidates = self.detect_lidar_loop_candidates(
            keyframe_id
        )

        for candidate in candidates:

            self.get_logger().info(
                f'LiDAR loop candidate: '
                f'KF {candidate["previous_id"]} <-> '
                f'KF {candidate["current_id"]} | '
                f'Similarity: {candidate["similarity"]:.4f} | '
                f'Shift: {candidate["shift"]}'
            )

            # Perform geometric verification
            verified_loop = self.verify_lidar_loop(
                candidate
            )

            if verified_loop is not None:

                success = self.add_lidar_loop_closure(
                    verified_loop
                )

                if success:
                    break


    def decompress_descriptors(self, compressed_data):

        data = bytes(compressed_data)

        if len(data) <= 12:
            raise ValueError("Invalid compressed descriptors")

        # Extract matrix information
        rows, cols, cv_type = struct.unpack('<iii', data[-12:])

        # Supported OpenCV descriptor types
        dtype_map = {
            0: np.uint8,
            5: np.float32
        }

        if cv_type not in dtype_map:
            raise ValueError(f"Unsupported descriptor type: {cv_type}")

        if rows <= 0 or cols <= 0:
            raise ValueError("Invalid descriptor dimensions")

        dtype = dtype_map[cv_type]

        # Decompress descriptor data
        raw_data = zlib.decompress(data[:-12])

        expected_size = rows * cols * np.dtype(dtype).itemsize

        if len(raw_data) != expected_size:
            raise ValueError("Descriptor size mismatch")

        # Convert bytes into a NumPy matrix
        descriptors = np.frombuffer(raw_data, dtype=dtype)
        descriptors = descriptors.reshape(rows, cols)

        return descriptors

    def match_features(self, previous_id, current_id):

        previous_descriptors = self.descriptor_database[previous_id]
        current_descriptors = self.descriptor_database[current_id]

        if len(previous_descriptors) == 0:
            return []

        if len(current_descriptors) < 2:
            return []

        # Find the two closest matches for each descriptor
        matches = self.feature_matcher.knnMatch(
            previous_descriptors,
            current_descriptors,
            k=2
        )

        good_matches = []

        # Reject ambiguous matches using the ratio test
        for pair in matches:

            if len(pair) < 2:
                continue

            m, n = pair

            if m.distance < self.match_ratio * n.distance:
                good_matches.append(m)

        return good_matches

    def detect_loop_candidates(self, current_id):

        candidates = []

        for previous_id in self.descriptor_database:

            # Exclude current and recent keyframes
            if current_id - previous_id < self.min_keyframe_gap:
                continue

            # Match previous and current keyframes
            good_matches = self.match_features(
                previous_id,
                current_id
            )

            num_matches = len(good_matches)

            # Reject weak candidates
            if num_matches < self.min_loop_matches:
                continue

            # Store potential loop closure candidate
            candidates.append({
                'previous_id': previous_id,
                'current_id': current_id,
                'num_matches': num_matches,
                'matches': good_matches
            })

        # Rank candidates by number of good matches
        candidates.sort(
            key=lambda candidate: candidate['num_matches'],
            reverse=True
        )

        # Return the strongest candidates
        return candidates[:self.max_loop_candidates]

    def geometric_verification(self, previous_id, current_id, matches):

        previous = self.visual_keyframe_database[previous_id].features
        current = self.visual_keyframe_database[current_id].features

        if len(current.left_camera_info) != 1:
            return None

        if len(current.local_transform) != 1:
            return None

        # Extract matched 3D and 2D points
        points_3d = []
        points_2d = []

        for match in matches:

            p3 = previous.points[match.queryIdx]
            p2 = current.key_points[match.trainIdx].pt

            xyz = [p3.x, p3.y, p3.z]
            uv = [p2.x, p2.y]

            if np.all(np.isfinite(xyz + uv)):
                points_3d.append(xyz)
                points_2d.append(uv)

        if len(points_3d) < self.min_inliers:
            return None

        points_3d = np.array(points_3d, dtype=np.float64)
        points_2d = np.array(points_2d, dtype=np.float64)

        # Calibration of the rectified left camera
        K = np.array(current.left_camera_info[0].p).reshape(3, 4)[:, :3]
        D = np.zeros(5)

        # OpenCV geometric verification
        success, rvec, tvec, inliers = cv2.solvePnPRansac(
            points_3d,
            points_2d,
            K,
            D,
            iterationsCount=self.ransac_iterations,
            reprojectionError=self.reprojection_threshold,
            confidence=0.99,
            flags=cv2.SOLVEPNP_EPNP
        )

        if not success or inliers is None:
            return None

        num_inliers = len(inliers)
        ratio = num_inliers / len(points_3d)

        self.get_logger().info(
            f'PnP: {num_inliers}/{len(points_3d)} inliers | '
            f'Ratio: {ratio:.2%}'
        )

        if num_inliers < self.min_inliers or ratio < self.min_inlier_ratio:
            return None

        # Convert OpenCV result into a transformation matrix
        R, _ = cv2.Rodrigues(rvec)

        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = tvec.flatten()

        # Camera-to-base transformation
        extrinsic = current.local_transform[0]
        q = extrinsic.rotation
        p = extrinsic.translation

        x, y, z, w = q.x, q.y, q.z, q.w

        T_base_camera = np.eye(4)

        T_base_camera[:3, :3] = np.array([
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
        ])

        T_base_camera[:3, 3] = [p.x, p.y, p.z]

        # Relative vehicle transformation: current to previous
        relative = np.linalg.inv(T_base_camera @ T)

        return {
            'rotation': relative[:3, :3],
            'translation': relative[:3, 3],
            'num_inliers': num_inliers,
            'inlier_ratio': ratio
        }

    def synchronized_callback(self, visual_msg, odom_msg):

        # Extract the corresponding fused pose
        x = odom_msg.pose.pose.position.x
        y = odom_msg.pose.pose.position.y

        q = odom_msg.pose.pose.orientation

        theta = atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        fused_pose = gtsam.Pose2(x, y, theta)

        # Store the fused pose for this visual keyframe
        keyframe_id = visual_msg.keyframe_id

        self.visual_fused_poses[keyframe_id] = fused_pose

        self.get_logger().info(
            f'Visual KF {keyframe_id} | '
            f'Associated fused pose: '
            f'x={x:.3f}, y={y:.3f}, theta={theta:.3f}'
        )

        # Continue the existing visual loop closure pipeline
        self.visual_keyframe_callback(visual_msg)

    def associate_graph_keyframe(self, visual_id):

        if not self.keyframes:
            return None

        visual_pose = self.visual_fused_poses[visual_id]

        stamp = self.visual_keyframe_database[visual_id].header.stamp
        visual_time = stamp.sec + stamp.nanosec * 1e-9

        graph_times = np.array([
            t.sec + t.nanosec * 1e-9
            for t in self.keyframe_timestamps
        ])

        differences = np.abs(graph_times - visual_time)

        graph_id = int(np.argmin(differences))

        if differences[graph_id] > 1.5:
            return None

        graph_pose = self.keyframes[graph_id]

        # Relative transformation using GTSAM
        offset = graph_pose.between(visual_pose)

        self.visual_graph_associations[visual_id] = graph_id
        self.visual_graph_offsets[visual_id] = offset

        self.get_logger().info(
            f'Visual KF {visual_id} -> Graph KF {graph_id} | '
            f'Offset: x={offset.x():.3f}, '
            f'y={offset.y():.3f}, '
            f'theta={offset.theta():.3f}'
        )

        return graph_id

    def add_visual_loop_closure(self, previous_id, current_id,
                            dx, dy, dtheta):

        # Associate both visual keyframes with graph vertices
        previous_graph_id = self.associate_graph_keyframe(previous_id)
        current_graph_id = self.associate_graph_keyframe(current_id)

        if previous_graph_id is None or current_graph_id is None:
            return False

        if previous_graph_id == current_graph_id:
            return False

        pair = tuple(sorted([previous_graph_id, current_graph_id]))

        if pair in self.added_loop_pairs:
            return False

        # Relative transformation obtained from OpenCV
        visual_relative_pose = gtsam.Pose2(dx, dy, dtheta)

        # Retrieve the offsets
        previous_offset = self.visual_graph_offsets[previous_id]
        current_offset = self.visual_graph_offsets[current_id]

        # Convert visual constraint into graph constraint
        graph_relative_pose = previous_offset.compose(
            visual_relative_pose
        ).compose(current_offset.inverse())

        # Add the loop closure factor
        self.add_loop_closure(
            previous_graph_id,
            current_graph_id,
            graph_relative_pose
        )

        self.added_loop_pairs.add(pair)

        # Optimize the graph again
        self.optimize_graph()

        self.get_logger().info(
            f'Automatic loop closure added: '
            f'Graph KF {previous_graph_id} <-> '
            f'Graph KF {current_graph_id}'
        )

        return True

    def detect_lidar_loop_candidates(self, current_id):

        current_descriptor = (
            self.lidar_descriptor_database[current_id]
        )

        candidates = []

        for previous_id, previous_descriptor in (
            self.lidar_descriptor_database.items()
        ):

            # Ignore recent keyframes
            if (
                current_id - previous_id
                < self.lidar_min_keyframe_gap
            ):
                continue

            similarity, shift = compare_scan_context(
                previous_descriptor,
                current_descriptor
            )

            # Reject low similarity
            if similarity < self.lidar_min_similarity:
                continue

            candidates.append({
                'previous_id': previous_id,
                'current_id': current_id,
                'similarity': similarity,
                'shift': shift
            })

        # Sort from highest to lowest similarity
        candidates.sort(
            key=lambda candidate: candidate['similarity'],
            reverse=True
        )

        return candidates[:self.lidar_max_candidates]

    def verify_lidar_loop(self, candidate):

        previous_id = candidate['previous_id']
        current_id = candidate['current_id']
        shift = candidate['shift']

        # Retrieve the original point clouds
        previous_points = (
            self.lidar_pointcloud_database[previous_id]
        )

        current_points = (
            self.lidar_pointcloud_database[current_id]
        )

        # Preprocess point clouds
        previous_cloud = preprocess(
            previous_points,
            voxel_size=self.lidar_voxel_size
        )

        current_cloud = preprocess(
            current_points,
            voxel_size=self.lidar_voxel_size
        )

        # Reject insufficient point clouds
        if (
            len(previous_cloud.points) < 50 or
            len(current_cloud.points) < 50
        ):
            return None

        # Estimate relative yaw from Scan Context
        yaw = shift * 2 * np.pi / self.sc_num_sectors

        c = np.cos(yaw)
        s = np.sin(yaw)

        # Initial transformation guess
        initial_transform = np.array([
            [c, -s, 0, 0],
            [s,  c, 0, 0],
            [0,  0, 1, 0],
            [0,  0, 0, 1]
        ], dtype=np.float64)

        # Perform ICP registration
        transformation, fitness, rmse = register(
            current_cloud,
            previous_cloud,
            max_corr_dist=self.lidar_max_corr_dist,
            init=initial_transform
        )

        self.get_logger().info(
            f'LiDAR ICP KF {previous_id} <-> '
            f'{current_id} | '
            f'Fitness: {fitness:.4f} | '
            f'RMSE: {rmse:.4f}'
        )

        # Reject invalid or poor registration
        if (
            not np.isfinite(transformation).all() or
            not np.isfinite(fitness) or
            not np.isfinite(rmse) or
            fitness < self.lidar_min_fitness or
            rmse > self.lidar_max_rmse
        ):

            self.get_logger().info(
                'LiDAR loop rejected'
            )

            return None

        # Extract planar relative transformation
        dx = transformation[0, 3]
        dy = transformation[1, 3]

        dtheta = np.arctan2(
            transformation[1, 0],
            transformation[0, 0]
        )

        self.get_logger().info(
            f'LiDAR loop verified: '
            f'KF {previous_id} <-> {current_id} | '
            f'dx: {dx:.3f} | '
            f'dy: {dy:.3f} | '
            f'dtheta: {np.degrees(dtheta):.2f} deg'
        )

        return {
            'previous_id': previous_id,
            'current_id': current_id,
            'transformation': transformation,
            'fitness': fitness,
            'rmse': rmse,
            'dx': dx,
            'dy': dy,
            'dtheta': dtheta
        }

    def synchronized_lidar_callback(
        self,
        lidar_msg,
        odom_msg
    ):

        keyframe_id = lidar_msg.keyframe_id

        # Extract fused position
        x = odom_msg.pose.pose.position.x
        y = odom_msg.pose.pose.position.y

        # Extract fused orientation
        q = odom_msg.pose.pose.orientation

        theta = np.arctan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

        # Construct fused Pose2
        fused_pose = gtsam.Pose2(
            x,
            y,
            theta
        )

        # Store corresponding fused pose
        self.lidar_fused_poses[keyframe_id] = fused_pose

        # Calculate timestamp difference
        lidar_time = (
            lidar_msg.header.stamp.sec +
            lidar_msg.header.stamp.nanosec * 1e-9
        )

        odom_time = (
            odom_msg.header.stamp.sec +
            odom_msg.header.stamp.nanosec * 1e-9
        )

        time_difference = abs(
            lidar_time - odom_time
        )

        self.get_logger().info(
            f'Synchronized LiDAR KF {keyframe_id} | '
            f'Fused x: {x:.3f} | '
            f'Fused y: {y:.3f} | '
            f'Yaw: {np.degrees(theta):.2f} deg | '
            f'Time difference: {time_difference:.4f} s'
        )

        # Continue existing LiDAR processing
        self.lidar_keyframe_callback(lidar_msg)

    def associate_lidar_graph_keyframe(self, lidar_id):

        if lidar_id not in self.lidar_fused_poses:
            return None

        if lidar_id not in self.lidar_keyframe_database:
            return None

        if len(self.keyframe_timestamps) == 0:
            return None

        # Get LiDAR keyframe timestamp
        stamp = self.lidar_keyframe_database[
            lidar_id
        ].header.stamp

        lidar_time = (
            stamp.sec + stamp.nanosec * 1e-9
        )

        # Calculate timestamp differences
        time_differences = []

        for graph_stamp in self.keyframe_timestamps:

            graph_time = (
                graph_stamp.sec +
                graph_stamp.nanosec * 1e-9
            )

            time_differences.append(
                abs(graph_time - lidar_time)
            )

        # Find nearest graph keyframe
        graph_id = int(np.argmin(time_differences))

        time_difference = time_differences[graph_id]

        # Reject distant timestamps
        if time_difference > self.lidar_max_association_time:
            return None

        # Retrieve corresponding poses
        graph_pose = self.keyframes[graph_id]

        lidar_pose = self.lidar_fused_poses[lidar_id]

        # Calculate relative pose offset
        offset = graph_pose.between(lidar_pose)

        # Store association
        self.lidar_graph_associations[lidar_id] = graph_id

        self.lidar_graph_offsets[lidar_id] = offset

        self.get_logger().info(
            f'LiDAR KF {lidar_id} -> '
            f'Graph KF {graph_id} | '
            f'Time difference: {time_difference:.3f} s | '
            f'Offset x: {offset.x():.3f} | '
            f'Offset y: {offset.y():.3f} | '
            f'Offset yaw: '
            f'{np.degrees(offset.theta()):.2f} deg'
        )

        return graph_id

    def add_lidar_loop_closure(self, verified_loop):

        previous_id = verified_loop['previous_id']
        current_id = verified_loop['current_id']

        # Find corresponding graph keyframes
        previous_graph_id = (
            self.associate_lidar_graph_keyframe(previous_id)
        )

        current_graph_id = (
            self.associate_lidar_graph_keyframe(current_id)
        )

        # Reject missing associations
        if (
            previous_graph_id is None or
            current_graph_id is None
        ):
            return False

        # Reject self-loop
        if previous_graph_id == current_graph_id:
            return False

        # Prevent duplicate loop factors
        pair = tuple(sorted([
            previous_graph_id,
            current_graph_id
        ]))

        if pair in self.added_loop_pairs:
            return False

        # Retrieve relative pose offsets
        previous_offset = (
            self.lidar_graph_offsets[previous_id]
        )

        current_offset = (
            self.lidar_graph_offsets[current_id]
        )

        # Construct relative pose measured by ICP
        lidar_relative_pose = gtsam.Pose2(
            verified_loop['dx'],
            verified_loop['dy'],
            verified_loop['dtheta']
        )

        # Convert LiDAR relative pose into graph relative pose
        graph_relative_pose = (
            previous_offset
            .compose(lidar_relative_pose)
            .compose(current_offset.inverse())
        )

        # Insert loop closure factor
        self.add_loop_closure(
            previous_graph_id,
            current_graph_id,
            graph_relative_pose
        )

        # Record inserted loop
        self.added_loop_pairs.add(pair)

        self.get_logger().info(
            f'LiDAR loop factor added: '
            f'Graph KF {previous_graph_id} <-> '
            f'Graph KF {current_graph_id} | '
            f'dx: {graph_relative_pose.x():.3f} | '
            f'dy: {graph_relative_pose.y():.3f} | '
            f'dtheta: '
            f'{np.degrees(graph_relative_pose.theta()):.2f} deg'
        )

        # Optimize the updated graph
        self.optimize_graph()

        return True



def main(args=None):

    rclpy.init(args=args)

    node = SLAMBackend()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()