"""Navigating to a goal behind the inner wall while mapping."""

import math

import launch_pytest
import pytest
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TwistStamped
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from sim_support import Robot, include, navigate, simulation


@launch_pytest.fixture
def navigation_launch():
    return LaunchDescription(
        [
            simulation(),
            include("r550_navigation", "navigation.launch.py", slam="true", use_sim_time="true"),
            ReadyToTest(),
        ]
    )


@pytest.mark.launch(fixture=navigation_launch)
def test_navigation():
    robot = Robot()
    strafing = []
    try:
        robot.node.create_subscription(
            TwistStamped, "cmd_vel/nav", lambda m: strafing.append(abs(m.twist.linear.y)), 100
        )
        assert robot.wait(lambda: robot.truth, 60.0)
        assert navigate(robot, 3.0, 1.5, 90.0) == GoalStatus.STATUS_SUCCEEDED
        x, y, _ = robot.pose()
        assert math.hypot(x - 3.0, y - 1.5) < 0.35
        # The robot is holonomic.
        assert max(strafing) > 0.05
    finally:
        robot.close()
