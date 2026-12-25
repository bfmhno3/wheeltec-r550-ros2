"""Sensors, drive and odometry of the simulated robot."""

import math

import launch_pytest
import pytest
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, LaserScan
from sim_support import Robot, simulation, yaw_of


@launch_pytest.fixture
def simulation_launch():
    return LaunchDescription([simulation(), ReadyToTest()])


@pytest.mark.launch(fixture=simulation_launch)
def test_simulation():
    robot = Robot()
    scans = []
    images = []
    try:
        robot.node.create_subscription(LaserScan, "scan", scans.append, qos_profile_sensor_data)
        robot.node.create_subscription(Image, "camera/image_raw", images.append, 10)

        def odometry():
            if not robot.tf.can_transform("odom", "base_footprint", Time()):
                return None
            return robot.tf.lookup_transform("odom", "base_footprint", Time()).transform

        assert robot.wait(lambda: scans and images and robot.truth and odometry(), 60.0)
        robot.sleep(1.0)

        scan = scans[-1]
        assert scan.header.frame_id == "lidar_link"
        assert len(scan.ranges) == 450
        assert sum(math.isfinite(r) for r in scan.ranges) >= 300
        ahead = round(-scan.angle_min / scan.angle_increment)
        # The inner wall.
        assert scan.ranges[ahead] == pytest.approx(1.45, abs=0.06)
        assert images[-1].header.frame_id == "camera_optical_frame"
        assert (images[-1].width, images[-1].height) == (640, 480)

        # Strafe left.
        robot.drive(2.0, vy=0.2)
        x, y, _ = robot.pose()
        assert 0.25 < y < 0.45
        assert abs(x) < 0.05
        # The last command expires and the robot stops.
        robot.sleep(1.5)
        x, y, _ = robot.pose()
        estimate = odometry().translation
        assert math.hypot(estimate.x - x, estimate.y - y) < 0.05
        robot.sleep(0.5)
        assert robot.pose()[:2] == pytest.approx((x, y), abs=0.005)

        # After turning left, forward is +y in the world: velocities are in the body frame.
        robot.drive(10.0, wz=0.6, until=lambda: robot.pose()[2] >= math.pi / 2 - 0.05)
        robot.publish("cmd_vel/teleop")
        robot.sleep(1.0)
        x, y, yaw = robot.pose()
        assert yaw == pytest.approx(math.pi / 2, abs=0.2)
        robot.drive(2.0, vx=0.2)
        robot.sleep(1.5)
        new_x, new_y, _ = robot.pose()
        assert (new_x - x, new_y - y) == pytest.approx(
            (0.48 * math.cos(yaw), 0.48 * math.sin(yaw)), abs=0.1
        )
        estimate = odometry()
        assert math.hypot(estimate.translation.x - new_x, estimate.translation.y - new_y) < 0.08
        assert yaw_of(estimate.rotation) == pytest.approx(yaw, abs=0.1)
    finally:
        robot.close()
