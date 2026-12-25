"""Following the pillar in front of the robot."""

import math

import launch_pytest
import pytest
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from sim_support import Robot, follow, include, simulation


@launch_pytest.fixture
def following_launch():
    return LaunchDescription(
        [
            simulation(x=-1.5, y=0.3, yaw=math.pi / 2),
            include("r550_following", "following.launch.py", target="laser", use_sim_time="true"),
            ReadyToTest(),
        ]
    )


@pytest.mark.launch(fixture=following_launch)
def test_follow_laser():
    robot = Robot()
    try:
        assert robot.wait(lambda: robot.truth, 60.0)

        def distance():
            x, y, _ = robot.pose()
            return math.hypot(x + 1.5, y - 1.5)

        assert distance() > 1.1
        follow(robot, "laser")
        robot.sleep(15.0)
        assert 0.5 < distance() < 0.85
    finally:
        robot.close()
