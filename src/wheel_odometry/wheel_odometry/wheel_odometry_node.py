"""Wheel odometry node: JointState -> nav_msgs/Odometry (differential drive)."""

from __future__ import annotations

import math
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped


def _yaw_to_quat(yaw: float):
    half = yaw * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


class WheelOdometryNode(Node):
    def __init__(self) -> None:
        super().__init__('wheel_odometry')

        self.declare_parameter('input_topic', 'wheel/joint_states')
        self.declare_parameter('output_topic', 'wheel/odom')
        self.declare_parameter('left_wheel_name', 'wheel_left')
        self.declare_parameter('right_wheel_name', 'wheel_right')
        self.declare_parameter('wheel_radius', 0.10)
        self.declare_parameter('wheel_separation', 0.60)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('max_dt', 1.0)
        self.declare_parameter('k_xy', 0.01)
        self.declare_parameter('k_yaw', 0.01)
        self.declare_parameter('init_xy_std', 0.01)
        self.declare_parameter('init_yaw_std', 0.001)
        self.declare_parameter('k_v', 0.05)
        self.declare_parameter('k_omega', 0.05)
        self.declare_parameter('v_floor', 0.01)
        self.declare_parameter('omega_floor', 0.01)

        self._input_topic = str(self.get_parameter('input_topic').value)
        self._output_topic = str(self.get_parameter('output_topic').value)
        self._left_name = str(self.get_parameter('left_wheel_name').value)
        self._right_name = str(self.get_parameter('right_wheel_name').value)
        self._r = float(self.get_parameter('wheel_radius').value)
        self._L = float(self.get_parameter('wheel_separation').value)
        self._odom_frame = str(self.get_parameter('odom_frame').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._publish_tf = bool(self.get_parameter('publish_tf').value)
        self._max_dt = float(self.get_parameter('max_dt').value)
        self._k_xy = float(self.get_parameter('k_xy').value)
        self._k_yaw = float(self.get_parameter('k_yaw').value)
        self._k_v = float(self.get_parameter('k_v').value)
        self._k_omega = float(self.get_parameter('k_omega').value)
        self._v_floor = float(self.get_parameter('v_floor').value)
        self._w_floor = float(self.get_parameter('omega_floor').value)

        if self._r <= 0.0:
            raise ValueError('wheel_radius must be > 0')
        if self._L <= 0.0:
            raise ValueError('wheel_separation must be > 0')
        if self._left_name == self._right_name:
            raise ValueError('left and right wheel names must differ')

        self._x = 0.0
        self._y = 0.0
        self._theta = 0.0
        self._var_x = float(self.get_parameter('init_xy_std').value) ** 2
        self._var_y = self._var_x
        self._var_yaw = float(self.get_parameter('init_yaw_std').value) ** 2

        self._prev_left: Optional[float] = None
        self._prev_right: Optional[float] = None
        self._prev_stamp_ns: Optional[int] = None

        self._sub = self.create_subscription(
            JointState, self._input_topic, self._on_joint_state,
            qos_profile_sensor_data)
        self._pub = self.create_publisher(Odometry, self._output_topic, 10)

        self._tf_broadcaster = None
        if self._publish_tf:
            from tf2_ros import TransformBroadcaster
            self._tf_broadcaster = TransformBroadcaster(self)
            self.get_logger().warn(
                'publish_tf=true — set false when sensor_fusion is running.')

        self.get_logger().info(
            f'wheel_odometry ready | in={self._input_topic} out={self._output_topic} '
            f'r={self._r}m L={self._L}m')

    def _on_joint_state(self, msg: JointState) -> None:
        idx: Dict[str, int] = {n: i for i, n in enumerate(msg.name)}
        if self._left_name not in idx or self._right_name not in idx:
            self.get_logger().error(
                f'missing required wheels (have={msg.name})',
                throttle_duration_sec=2.0)
            return

        left = float(msg.position[idx[self._left_name]])
        right = float(msg.position[idx[self._right_name]])
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds

        if self._prev_stamp_ns is None:
            self._prev_left = left
            self._prev_right = right
            self._prev_stamp_ns = stamp_ns
            self.get_logger().info('baseline set (first sample)')
            return

        dt = (stamp_ns - self._prev_stamp_ns) * 1e-9
        if dt <= 1e-6 or dt > self._max_dt:
            self._prev_left = left
            self._prev_right = right
            self._prev_stamp_ns = stamp_ns
            return

        ds_left = (left - self._prev_left) * self._r
        ds_right = (right - self._prev_right) * self._r
        ds = 0.5 * (ds_left + ds_right)
        d_theta = (ds_right - ds_left) / self._L

        theta_mid = self._theta + 0.5 * d_theta
        self._x += ds * math.cos(theta_mid)
        self._y += ds * math.sin(theta_mid)
        self._theta = math.atan2(
            math.sin(self._theta + d_theta),
            math.cos(self._theta + d_theta))

        self._var_x += (self._k_xy * ds) ** 2
        self._var_y += (self._k_xy * ds) ** 2
        self._var_yaw += (self._k_yaw * d_theta) ** 2 + (self._k_xy * ds) ** 2

        v = ds / dt
        omega = d_theta / dt

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        qx, qy, qz, qw = _yaw_to_quat(self._theta)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        pose_cov = [0.0] * 36
        pose_cov[0] = self._var_x
        pose_cov[7] = self._var_y
        pose_cov[14] = 1e-6
        pose_cov[21] = 1e-6
        pose_cov[28] = 1e-6
        pose_cov[35] = self._var_yaw
        odom.pose.covariance = pose_cov

        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = omega
        var_v = max(self._k_v * abs(v), self._v_floor) ** 2
        var_w = max(self._k_omega * abs(omega), self._w_floor) ** 2
        twist_cov = [0.0] * 36
        twist_cov[0] = var_v
        twist_cov[35] = var_w
        twist_cov[7] = max(var_v, 1e-4) 
        odom.twist.covariance = twist_cov

        self._pub.publish(odom)

        if self._tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = msg.header.stamp
            tf.header.frame_id = self._odom_frame
            tf.child_frame_id = self._base_frame
            tf.transform.translation.x = self._x
            tf.transform.translation.y = self._y
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self._tf_broadcaster.sendTransform(tf)

        self._prev_left = left
        self._prev_right = right
        self._prev_stamp_ns = stamp_ns


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WheelOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
