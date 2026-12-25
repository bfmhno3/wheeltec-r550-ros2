"""Publish the robot model and its transforms."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    urdf = get_package_share_path("r550_description") / "urdf" / "r550.urdf"
    return LaunchDescription(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": urdf.read_text()}],
            )
        ]
    )
