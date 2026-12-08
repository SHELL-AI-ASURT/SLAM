from math import atan2, cos, sin, sqrt
import struct
import zlib

import cv2
from geometry_msgs.msg import PoseStamped
import gtsam
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node
from slam_interfaces.msg import VisualKeyframe

"""import struct
from math import atan2, cos, sin, sqrt
import zlib

import cv2
import gtsam
import numpy as np
from geometry_msgs.msg import PoseStamped
import rclpy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from slam_interfaces.msg import VisualKeyframe
"""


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
            [s, -c, -c*dx - s*dy],
            [0,  0, -1]
        ])

        # Jacobian with respect to current pose
        J2 = np.array([
            [c, s, 0],
            [-s, c, 0],
            [0, 0, 1]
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
            [cr, sr, 0],
            [-sr, cr, 0],
            [0,  0, 1]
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

    def decompress_descriptors(self, compressed_data):

        data = bytes(compressed_data)

        if len(data) <= 12:
            raise ValueError('Invalid compressed descriptors')

        # Extract matrix information
        rows, cols, cv_type = struct.unpack('<iii', data[-12:])

        # Supported OpenCV descriptor types
        dtype_map = {
            0: np.uint8,
            5: np.float32
        }

        if cv_type not in dtype_map:
            raise ValueError(f'Unsupported descriptor type: {cv_type}')

        if rows <= 0 or cols <= 0:
            raise ValueError('Invalid descriptor dimensions')

        dtype = dtype_map[cv_type]

        # Decompress descriptor data
        raw_data = zlib.decompress(data[:-12])

        expected_size = rows * cols * np.dtype(dtype).itemsize

        if len(raw_data) != expected_size:
            raise ValueError('Descriptor size mismatch')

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


def main(args=None):

    rclpy.init(args=args)

    node = SLAMBackend()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
