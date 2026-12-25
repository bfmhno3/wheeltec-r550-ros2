"""The line follower steers toward the line and stops without one."""

import time

import launch_pytest
import pytest
import rclpy
from geometry_msgs.msg import TwistStamped
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from launch_ros.actions import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool

WIDTH = 64
HEIGHT = 48


@launch_pytest.fixture
def follower_launch():
    node = Node(package="r550_following", executable="line_follower_node")
    return LaunchDescription([node, ReadyToTest()])


@pytest.mark.launch(fixture=follower_launch)
def test_line_follower():
    rclpy.init()
    node = rclpy.create_node("test_line_follower")
    commands = []
    try:
        node.create_subscription(TwistStamped, "cmd_vel/app", commands.append, 10)
        images = node.create_publisher(Image, "camera/image_raw", qos_profile_sensor_data)

        def show(line_column, seconds=1.0):
            """Publishes images with a red stripe and returns the last command."""
            commands.clear()
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                pixels = bytearray([128] * (WIDTH * HEIGHT * 3))
                if line_column is not None:
                    for row in range(HEIGHT):
                        start = 3 * (row * WIDTH + line_column - 4)
                        pixels[start : start + 24] = bytes((20, 20, 200)) * 8
                image = Image(
                    height=HEIGHT, width=WIDTH, encoding="bgr8", step=3 * WIDTH, data=bytes(pixels)
                )
                image.header.stamp = node.get_clock().now().to_msg()
                images.publish(image)
                rclpy.spin_once(node, timeout_sec=0.05)
            return commands[-1].twist if commands else None

        client = node.create_client(SetBool, "line_follower/enable")
        assert client.wait_for_service(timeout_sec=10.0)
        # Disabled by default.
        assert show(16) is None

        future = client.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        left = show(16)
        assert left.linear.x > 0.0
        assert left.angular.z > 0.0
        assert show(48).angular.z < 0.0

        lost = show(None)
        assert lost.linear.x == 0.0
        assert lost.angular.z == 0.0
    finally:
        node.destroy_node()
        rclpy.shutdown()
