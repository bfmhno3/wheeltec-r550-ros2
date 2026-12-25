"""Navigating in the saved map of the flat with AMCL."""

import math

import launch_pytest
import pytest
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_path
from geometry_msgs.msg import PoseWithCovarianceStamped
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from sim_support import Robot, include, navigate, simulation


@launch_pytest.fixture
def localization_launch():
    map_file = get_package_share_path("r550_simulation") / "maps" / "apartment.yaml"
    return LaunchDescription(
        [
            simulation(),
            include("r550_navigation", "navigation.launch.py", map=map_file, use_sim_time="true"),
            ReadyToTest(),
        ]
    )


@pytest.mark.launch(fixture=localization_launch)
def test_localization():
    robot = Robot()
    estimates = []
    try:
        robot.node.create_subscription(PoseWithCovarianceStamped, "amcl_pose", estimates.append, 1)
        initial = robot.node.create_publisher(PoseWithCovarianceStamped, "initialpose", 1)
        assert robot.wait(lambda: robot.truth and initial.get_subscription_count() > 0, 60.0)

        def localized():
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id = "map"
            pose.pose.pose.orientation.w = 1.0
            pose.pose.covariance[0] = pose.pose.covariance[7] = 0.05
            pose.pose.covariance[35] = 0.02
            initial.publish(pose)
            robot.wait(lambda: estimates, 1.0)
            return estimates

        # AMCL ignores the pose until it is active.
        assert robot.wait(localized, 60.0)
        assert navigate(robot, -1.0, -1.0, 60.0) == GoalStatus.STATUS_SUCCEEDED
        x, y, _ = robot.pose()
        assert math.hypot(x + 1.0, y + 1.0) < 0.35
    finally:
        robot.close()
