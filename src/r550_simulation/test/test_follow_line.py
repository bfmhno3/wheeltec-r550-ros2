"""Driving along the red line."""

import launch_pytest
import pytest
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from sim_support import Robot, include, simulation
from std_srvs.srv import SetBool


@launch_pytest.fixture
def following_launch():
    return LaunchDescription(
        [
            simulation(x=-2.3, y=-2.0),
            include("r550_following", "following.launch.py", target="line", use_sim_time="true"),
            ReadyToTest(),
        ]
    )


@pytest.mark.launch(fixture=following_launch)
def test_follow_line():
    robot = Robot()
    try:
        client = robot.node.create_client(SetBool, "line_follower/enable")
        assert robot.wait(lambda: robot.truth and client.service_is_ready(), 60.0)
        robot.sleep(2.0)
        start = robot.pose()[0]
        future = client.call_async(SetBool.Request(data=True))
        assert robot.wait(future.done, 10.0)
        worst = []

        def travelled():
            worst.append(abs(robot.pose()[1] + 2.0))
            return robot.pose()[0] - start > 1.0

        end = robot.now() + 20.0
        assert robot.wait(lambda: travelled() or robot.now() > end, 100.0)
        assert robot.pose()[0] - start > 1.0
        assert max(worst) < 0.1
    finally:
        robot.close()
