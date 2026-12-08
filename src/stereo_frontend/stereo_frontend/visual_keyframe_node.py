from math import atan2, cos, degrees, isfinite, radians, sin, sqrt

from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rtabmap_msgs.msg import SensorData
from slam_interfaces.msg import VisualKeyframe


class VisualKeyframeNode(Node):

    def __init__(self):
        super().__init__('visual_keyframe_node')

        self.odom_sub = Subscriber(
            self,
            Odometry,
            '/visual_odom'
        )

        self.features_sub = Subscriber(
            self,
            SensorData,
            '/odom_sensor_data/features'
        )

        self.sync = TimeSynchronizer(
            [self.odom_sub, self.features_sub],
            queue_size=20
        )

        self.keyframe_publisher = self.create_publisher(
            VisualKeyframe,
            '/visual_keyframes',
            10
        )

        self.sync.registerCallback(self.synchronized_callback)

        # Keyframe selection parameters
        self.distance_threshold = 0.5
        self.rotation_threshold = radians(15)
        self.min_features = 100
        self.min_valid_points = 50

        self.last_keyframe_pose = None
        self.keyframe_id = 0

        self.get_logger().info('Visual Keyframe Node started')

    def synchronized_callback(self, odom_msg, features_msg):

        # Extract position
        x = odom_msg.pose.pose.position.x
        y = odom_msg.pose.pose.position.y

        # Extract yaw from quaternion
        q = odom_msg.pose.pose.orientation

        theta = atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

        if not all(isfinite(v) for v in (x, y, theta)):
            return

        # Check feature quality
        num_features = len(features_msg.key_points)

        valid_points = sum(
            1 for p in features_msg.points
            if isfinite(p.x)
            and isfinite(p.y)
            and isfinite(p.z)
        )

        if num_features < self.min_features:
            return

        if valid_points < self.min_valid_points:
            return

        if len(features_msg.descriptors) == 0:
            return

        if len(features_msg.points) != num_features:
            return

        # Save the first valid frame
        if self.last_keyframe_pose is None:

            self.save_keyframe(
                x, y, theta,
                num_features, valid_points,
                odom_msg, features_msg
            )

            return

        # Calculate displacement
        last_x, last_y, last_theta = self.last_keyframe_pose

        distance = sqrt(
            (x - last_x)**2 +
            (y - last_y)**2
        )

        # Calculate rotation change
        angle_difference = theta - last_theta

        rotation = abs(
            atan2(
                sin(angle_difference),
                cos(angle_difference)
            )
        )

        # Keyframe selection condition
        if (
            distance >= self.distance_threshold
            or rotation >= self.rotation_threshold
        ):

            self.save_keyframe(
                x, y, theta,
                num_features, valid_points,
                odom_msg, features_msg
            )

    def save_keyframe(
        self, x, y, theta,
        num_features, valid_points,
        odom_msg, features_msg
    ):

        self.last_keyframe_pose = (x, y, theta)

        # Create the visual keyframe message
        keyframe = VisualKeyframe()

        keyframe.header = odom_msg.header
        keyframe.keyframe_id = self.keyframe_id
        keyframe.odometry = odom_msg
        keyframe.features = features_msg

        # Publish the visual keyframe
        self.keyframe_publisher.publish(keyframe)

        self.get_logger().info(
            f'Published Visual Keyframe {self.keyframe_id}: '
            f'x={x:.2f}, y={y:.2f}, '
            f'yaw={degrees(theta):.2f} deg | '
            f'Features={num_features} | '
            f'Valid 3D points={valid_points}'
        )

        self.keyframe_id += 1


def main(args=None):

    rclpy.init(args=args)
    node = VisualKeyframeNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
