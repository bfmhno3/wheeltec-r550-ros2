"""Take text requests on `assistant/request`. The API key comes from R550_LLM_API_KEY."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    places = get_package_share_path("r550_assistant") / "config" / "places.yaml"
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("places_file", default_value=str(places)),
            SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
            Node(
                package="r550_assistant",
                executable="assistant_node",
                name="assistant",
                parameters=[{"places_file": LaunchConfiguration("places_file")}],
            ),
        ]
    )
