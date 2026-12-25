"""Approaching the ArUco marker on the wall."""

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
            simulation(x=-1.5, yaw=math.pi),
            include("r550_following", "following.launch.py", target="aruco", use_sim_time="true"),
            ReadyToTest(),
        ]
    )


@pytest.mark.launch(fixture=following_launch)
def test_follow_aruco():
    robot = Robot()
    try:
        assert robot.wait(lambda: robot.truth, 60.0)
        follow(robot, "aruco")
        robot.sleep(15.0)
        x, y, _ = robot.pose()
        assert 0.45 < math.hypot(x + 2.94, y) < 0.8
    finally:
        robot.close()
