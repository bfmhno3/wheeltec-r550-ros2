"""Show the robot model in RViz."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_path("r550_description")
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(share / "launch" / "description.launch.py"))
            ),
            # Publishes zero for the wheel joints so that their transforms exist.
            Node(package="joint_state_publisher", executable="joint_state_publisher"),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(share / "rviz" / "display.rviz")],
            ),
        ]
    )
