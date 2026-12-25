"""Map with slam_toolbox while driving."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    params = get_package_share_path("r550_navigation") / "config" / "slam.yaml"
    # slam_toolbox's own launch file is not used: its LifecycleNode actions make launch fail on
    # shutdown when another process asks for the shutdown too, as Gazebo does.
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                parameters=[str(params), {"use_lifecycle_manager": True}],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_slam",
                parameters=[{"autostart": True, "node_names": ["slam_toolbox"]}],
            ),
        ]
    )
