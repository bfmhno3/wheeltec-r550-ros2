"""The real driver against the controller emulator."""

import os
import signal
import subprocess
import tempfile
import time

import launch_pytest
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from launch_ros.actions import Node
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState

PORT = os.path.join(tempfile.mkdtemp(), "controller")


def start_emulator():
    executable = os.path.join(
        get_package_prefix("r550_simulation"), "lib", "r550_simulation", "emulator_node"
    )
    return subprocess.Popen([executable, "--ros-args", "-p", f"port_link:={PORT}"])


def stop(process):
    process.send_signal(signal.SIGINT)
    process.wait(timeout=10)


@launch_pytest.fixture
def driver_launch():
    base = Node(package="r550_base", executable="base_node", parameters=[{"port": PORT}])
    return LaunchDescription([base, ReadyToTest()])


class Robot:
    def __init__(self):
        self.node = rclpy.create_node("test_base_driver")
        self.odom = None
        self.imu = None
        self.joints = None
        self.level = None
        self.node.create_subscription(Odometry, "wheel_odom", self.on_odom, 10)
        self.node.create_subscription(Imu, "imu/data", lambda m: setattr(self, "imu", m), 10)
        self.node.create_subscription(
            JointState, "joint_states", lambda m: setattr(self, "joints", m), 10
        )
        self.node.create_subscription(DiagnosticArray, "/diagnostics", self.on_diagnostics, 10)
        self.publisher = self.node.create_publisher(TwistStamped, "cmd_vel", 10)

    def on_odom(self, message):
        self.odom = message

    def on_diagnostics(self, message):
        for status in message.status:
            if status.name.endswith("controller"):
                self.level = status.level

    def drive(self, seconds, vy, until=lambda: False):
        """Publishes `vy` at 20 Hz; None publishes nothing."""
        deadline = time.monotonic() + seconds
        next_publish = 0.0
        while time.monotonic() < deadline and not until():
            if vy is not None and time.monotonic() >= next_publish:
                command = TwistStamped()
                command.twist.linear.y = vy
                self.publisher.publish(command)
                next_publish = time.monotonic() + 0.05
            rclpy.spin_once(self.node, timeout_sec=0.01)
        return until()

    def set_enable_switch(self, on):
        client = self.node.create_client(SetParameters, "controller_emulator/set_parameters")
        assert client.wait_for_service(timeout_sec=5.0)
        parameter = Parameter("enable_switch", value=on).to_parameter_msg()
        future = client.call_async(SetParameters.Request(parameters=[parameter]))
        assert self.drive(5.0, None, future.done)


@pytest.mark.launch(fixture=driver_launch)
def test_driver():
    rclpy.init()
    robot = Robot()
    emulator = start_emulator()
    try:
        assert robot.drive(10.0, None, lambda: robot.odom and robot.imu and robot.joints)
        assert robot.joints.name == ["wheel_a_joint", "wheel_b_joint", "wheel_c_joint"]
        assert robot.imu.header.frame_id == "controller_link"

        robot.drive(2.0, 0.2)
        assert robot.odom.twist.twist.linear.y == pytest.approx(0.2, abs=0.01)
        assert robot.odom.pose.pose.position.y > 0.2
        assert abs(robot.odom.pose.pose.position.x) < 0.01

        # Stale commands are replaced by zero.
        assert robot.drive(1.5, None, lambda: robot.odom.twist.twist.linear.y == 0.0)

        robot.set_enable_switch(False)
        y = robot.odom.pose.pose.position.y
        robot.drive(1.5, 0.2)
        assert robot.odom.pose.pose.position.y == pytest.approx(y, abs=1e-3)
        assert robot.drive(3.0, None, lambda: robot.level == DiagnosticStatus.WARN)

        stop(emulator)
        emulator = start_emulator()
        robot.odom = None
        assert robot.drive(3.0, None, lambda: robot.odom is not None)
    finally:
        stop(emulator)
        robot.node.destroy_node()
        rclpy.shutdown()
