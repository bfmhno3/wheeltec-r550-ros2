"""Exploring the flat from the start position."""

import launch_pytest
import pytest
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from sim_support import Robot, include, simulation
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


@launch_pytest.fixture
def exploration_launch():
    return LaunchDescription(
        [
            simulation(),
            include("r550_exploration", "exploration.launch.py", use_sim_time="true"),
            ReadyToTest(),
        ]
    )


@pytest.mark.launch(fixture=exploration_launch)
def test_exploration():
    robot = Robot()
    maps = []
    active = []
    try:
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        robot.node.create_subscription(OccupancyGrid, "map", maps.append, latched)
        robot.node.create_subscription(Bool, "exploration/active", active.append, latched)
        client = robot.node.create_client(SetBool, "exploration/enable")
        assert robot.wait(lambda: maps and active and client.service_is_ready(), 90.0)
        assert not active[-1].data

        future = client.call_async(SetBool.Request(data=True))
        assert robot.wait(future.done, 10.0)
        assert robot.wait(lambda: active[-1].data, 10.0)
        start = robot.now()
        assert robot.wait(lambda: not active[-1].data or robot.now() - start > 170.0, 600.0)
        assert not active[-1].data, "not finished after 170 s"
        # A free cell is 0, or close to it.
        free = sum(0 <= cell <= 25 for cell in maps[-1].data)
        assert free * maps[-1].info.resolution ** 2 > 30.0
    finally:
        robot.close()
