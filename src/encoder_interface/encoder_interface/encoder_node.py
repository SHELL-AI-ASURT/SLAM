"""Wheel encoder interface node."""

from __future__ import annotations

import math
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from encoder_interface.drivers import create_driver


class EncoderNode(Node):
    def __init__(self) -> None:
        super().__init__('encoder_interface')

        self.declare_parameter('wheel_names', ['wheel_left', 'wheel_right'])
        self.declare_parameter('ticks_per_rev', 1024.0)
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('driver_type', 'simulated')
        self.declare_parameter('driver_params', '')

        self._wheel_names: List[str] = list(self.get_parameter('wheel_names').value)
        self._ticks_per_rev: float = float(self.get_parameter('ticks_per_rev').value)
        rate: float = float(self.get_parameter('publish_rate_hz').value)
        driver_type: str = str(self.get_parameter('driver_type').value)
        driver_params: str = str(self.get_parameter('driver_params').value)

        if self._ticks_per_rev <= 0.0:
            raise ValueError('ticks_per_rev must be > 0')
        if rate <= 0.0:
            raise ValueError('publish_rate_hz must be > 0')

        self._n = len(self._wheel_names)

        self._driver = create_driver(driver_type, driver_params, self._n)
        self._driver.open()
        self.get_logger().info(
            f'encoder_interface ready | driver={driver_type} '
            f'wheels={self._wheel_names} tpr={self._ticks_per_rev} rate={rate}Hz')

        self._prev_ticks: Optional[List[float]] = None
        self._prev_time_ns: Optional[int] = None

        self._pub = self.create_publisher(
            JointState, 'wheel/joint_states', qos_profile_sensor_data)

        self._timer = self.create_timer(1.0 / rate, self._on_timer)

    def _on_timer(self) -> None:
        ticks = self._driver.read_ticks()
        if ticks is None or len(ticks) != self._n:
            return

        now_ns = self.get_clock().now().nanoseconds
        positions = [(t / self._ticks_per_rev) * 2.0 * math.pi for t in ticks]

        velocities = None
        if self._prev_ticks is not None and self._prev_time_ns is not None:
            dt = (now_ns - self._prev_time_ns) * 1e-9
            if dt > 1e-6:
                velocities = [
                    ((t - p) / self._ticks_per_rev) * 2.0 * math.pi / dt
                    for t, p in zip(ticks, self._prev_ticks)]

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self._wheel_names)
        msg.position = positions
        if velocities is not None:
            msg.velocity = velocities
        self._pub.publish(msg)

        self._prev_ticks = list(ticks)
        self._prev_time_ns = now_ns

    def destroy_node(self) -> bool:
        try:
            self._driver.close()
        except Exception as exc:
            self.get_logger().warn(f'driver close failed: {exc}')
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EncoderNode()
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
