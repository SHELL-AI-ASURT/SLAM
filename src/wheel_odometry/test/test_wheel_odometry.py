"""Relational unit tests for wheel_odometry."""

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry

from wheel_odometry.wheel_odometry_node import WheelOdometryNode


LEFT = 'wheel_left'
RIGHT = 'wheel_right'


def _make_js(sec, left, right):
    msg = JointState()
    msg.header.stamp = Time(seconds=sec).to_msg()
    msg.name = [LEFT, RIGHT]
    msg.position = [left, right]
    msg.velocity = []
    msg.effort = []
    return msg


class Harness:
    def __init__(self):
        self.node = WheelOdometryNode()
        self.odom_sub = Node('test_odom_sub')
        self.received = []
        self.odom_sub.create_subscription(
            Odometry, 'wheel/odom', self.received.append, 10)
        self.js_pub = Node('test_js_pub')
        self._pub = self.js_pub.create_publisher(
            JointState, 'wheel/joint_states', qos_profile_sensor_data)
        self.exec = SingleThreadedExecutor()
        for n in (self.node, self.odom_sub, self.js_pub):
            self.exec.add_node(n)

    def publish(self, msg, spins=20):
        self._pub.publish(msg)
        for _ in range(spins):
            self.exec.spin_once(timeout_sec=0.05)

    def close(self):
        self.exec.shutdown()
        for n in (self.js_pub, self.odom_sub, self.node):
            n.destroy_node()


@pytest.fixture
def harness():
    rclpy.init()
    h = Harness()
    try:
        yield h
    finally:
        h.close()
        if rclpy.ok():
            rclpy.shutdown()


def test_first_message_does_not_publish(harness):
    harness.publish(_make_js(1.0, 0.0, 0.0))
    assert harness.received == []


def test_straight_line(harness):
    harness.publish(_make_js(1.0, 0.0, 0.0))
    harness.publish(_make_js(1.1, 1.0, 1.0))
    assert len(harness.received) == 1
    o = harness.received[0]
    assert o.pose.pose.position.x > 0.0
    assert abs(o.pose.pose.position.y) < 1e-6
    assert abs(o.pose.pose.orientation.z) < 1e-9
    assert o.twist.twist.linear.x > 0.0


def test_pure_rotation(harness):
    harness.publish(_make_js(1.0, 0.0, 0.0))
    harness.publish(_make_js(1.1, -1.0, 1.0))
    o = harness.received[0]
    assert abs(o.pose.pose.position.x) < 1e-6
    assert o.pose.pose.orientation.z > 0.0
    assert o.twist.twist.angular.z > 0.0


def test_missing_name(harness):
    msg = JointState()
    msg.header.stamp = Time(seconds=1.0).to_msg()
    msg.name = [LEFT]
    msg.position = [0.0]
    harness.publish(msg)
    assert harness.received == []


def test_covariance_grows(harness):
    harness.publish(_make_js(1.0, 0.0, 0.0))
    harness.publish(_make_js(1.1, 1.0, 1.0))
    v1 = harness.received[0].pose.covariance[0]
    harness.publish(_make_js(1.2, 2.0, 2.0))
    v2 = harness.received[1].pose.covariance[0]
    assert v2 > v1 > 0.0
