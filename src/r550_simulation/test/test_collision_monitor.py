"""Autonomous commands cannot drive into a wall; the operator's are not restricted."""

import launch_pytest
import pytest
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from sim_support import Robot, simulation

# The near face of the inner wall and the radius of the robot's hull.
WALL_X = 1.45
HULL_RADIUS = 0.135


@launch_pytest.fixture
def simulation_launch():
    return LaunchDescription([simulation(), ReadyToTest()])


@pytest.mark.launch(fixture=simulation_launch)
def test_collision_monitor():
    robot = Robot()
    try:
        assert robot.wait(lambda: robot.truth, 60.0)
        robot.sleep(3.0)
        robot.drive(12.0, topic="cmd_vel/app", vx=0.3)
        x = robot.pose()[0]
        assert x > 0.8
        assert WALL_X - x - HULL_RADIUS > 0.02

        # The same command from the operator drives on until the hull touches the wall.
        robot.drive(1.0, vx=0.3)
        robot.sleep(1.0)
        assert WALL_X - robot.pose()[0] - HULL_RADIUS < 0.01
    finally:
        robot.close()
