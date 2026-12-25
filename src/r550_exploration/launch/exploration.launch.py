"""Map the surroundings autonomously; `~/enable` of the node starts the robot."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    navigation = get_package_share_path("r550_navigation") / "launch" / "navigation.launch.py"
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(navigation)),
                launch_arguments={"slam": "true"}.items(),
            ),
            Node(package="r550_exploration", executable="exploration_node", name="exploration"),
        ]
    )
