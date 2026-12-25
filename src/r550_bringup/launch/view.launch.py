"""Show a running robot in RViz."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    rviz = get_package_share_path("r550_bringup") / "rviz" / "robot.rviz"
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "fixed_frame",
                default_value="odom",
                description="map for navigation: AMCL ignores initial poses given in another frame",
            ),
            SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(rviz), "-f", LaunchConfiguration("fixed_frame")],
            ),
        ]
    )
