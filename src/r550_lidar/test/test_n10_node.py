"""The node on a pseudo terminal: a synthetic lidar on the other end."""

import math
import os
import pty
import select
import time
import tty

import launch_pytest
import pytest
import rclpy
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from launch_ros.actions import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool

MASTER, SLAVE = pty.openpty()
tty.setraw(SLAVE)


def motor_command(on):
    command = bytearray(188)
    command[0:3] = b"\xa5\x5a\x55"
    command[184:188] = bytes((1, 1) if on else (3, 0)) + b"\xfa\xfb"
    return bytes(command)


def packet(start_cdeg, distances_mm):
    frame = bytearray(b"\xa5\x5a\x3a\x00\x00")
    frame += start_cdeg.to_bytes(2, "big")
    for distance in distances_mm:
        frame += distance.to_bytes(2, "big") + b"\x64"
    frame += ((start_cdeg + 1200) % 36000).to_bytes(2, "big")
    frame.append(sum(frame) % 256)
    return bytes(frame)


def revolution():
    """A room at 3 m with a wall at 1 m on the left (raw azimuth 270 degrees)."""
    packets = []
    for index in range(30):
        start = 1200 * index
        distances = [1000 if 26000 <= start + 80 * i <= 28000 else 3000 for i in range(16)]
        packets.append(packet(start, distances))
    return b"".join(packets)


def read_exactly(size, timeout_s=5.0):
    data = b""
    deadline = time.monotonic() + timeout_s
    while len(data) < size and time.monotonic() < deadline:
        if select.select([MASTER], [], [], 0.1)[0]:
            data += os.read(MASTER, size - len(data))
    return data


@launch_pytest.fixture
def n10_launch():
    node = Node(
        package="r550_lidar", executable="n10_node", parameters=[{"port": os.ttyname(SLAVE)}]
    )
    return LaunchDescription([node, ReadyToTest()])


@pytest.mark.launch(fixture=n10_launch)
def test_scan_and_motor():
    rclpy.init()
    node = rclpy.create_node("test_n10")
    scans = []
    try:
        node.create_subscription(LaserScan, "scan", scans.append, qos_profile_sensor_data)
        # The node starts the motor once it has opened the port.
        assert read_exactly(188) == motor_command(True)

        def spin_until(condition, timeout_s=5.0):
            deadline = time.monotonic() + timeout_s
            while not condition() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            return condition()

        assert spin_until(lambda: node.count_publishers("scan") == 1)
        time.sleep(0.5)
        # Data before the first wrap is discarded, so the second revolution is the first scan.
        os.write(MASTER, revolution())
        os.write(MASTER, revolution())
        os.write(MASTER, packet(0, [3000] * 16))
        assert spin_until(lambda: scans)
        scan = scans[0]
        assert scan.header.frame_id == "lidar_link"
        assert len(scan.ranges) == 450
        left = round((math.pi / 2 - scan.angle_min) / scan.angle_increment)
        right = round((-math.pi / 2 - scan.angle_min) / scan.angle_increment)
        assert scan.ranges[left] == pytest.approx(1.0)
        assert scan.ranges[right] == pytest.approx(3.0)

        client = node.create_client(SetBool, "n10/set_motor")
        assert client.wait_for_service(timeout_sec=5.0)
        future = client.call_async(SetBool.Request(data=False))
        assert spin_until(future.done)
        assert future.result().success
        assert read_exactly(188) == motor_command(False)
    finally:
        node.destroy_node()
        rclpy.shutdown()
