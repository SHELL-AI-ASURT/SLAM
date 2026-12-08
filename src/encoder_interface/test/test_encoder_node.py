import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from encoder_interface.encoder_node import EncoderNode


def test_encoder_publishes_jointstate():
    if not rclpy.ok():
        rclpy.init()

    encoder = EncoderNode()
    sub = Node('test_sub')

    received = []
    sub.create_subscription(
        JointState, 'wheel/joint_states', received.append,
        qos_profile_sensor_data,
    )

    executor = SingleThreadedExecutor()
    executor.add_node(encoder)
    executor.add_node(sub)

    try:
        for _ in range(50):
            executor.spin_once(timeout_sec=0.1)
            if received:
                break
    finally:
        executor.shutdown()
        sub.destroy_node()
        encoder.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    assert received, 'no JointState received within 5s'
    msg = received[0]
    assert len(msg.name) == 2
    assert len(msg.position) == 2
    assert msg.header.stamp.sec > 0
