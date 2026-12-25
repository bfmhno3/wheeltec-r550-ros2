"""Run Nav2, localizing in a saved map or while mapping with slam_toolbox."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterFile

# nav2_bringup is not used: it also starts docking, routing, a second collision monitor and a
# following server that bypasses the monitor.
NAVIGATION = [
    ("nav2_controller", "controller_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_smoother", "smoother_server", []),
    ("nav2_planner", "planner_server", []),
    ("nav2_behaviors", "behavior_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_bt_navigator", "bt_navigator", []),
    ("nav2_waypoint_follower", "waypoint_follower", []),
    (
        "nav2_velocity_smoother",
        "velocity_smoother",
        [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel/nav")],
    ),
]


def lifecycle_manager(name, node_names):
    return Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name=name,
        parameters=[{"autostart": True, "node_names": node_names}],
    )


def navigation(context):
    share = get_package_share_path("r550_navigation")
    params = ParameterFile(str(share / "config" / "nav2.yaml"), allow_substs=True)
    actions = []
    if LaunchConfiguration("slam").perform(context).lower() == "true":
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(share / "launch" / "slam.launch.py"))
            )
        )
    else:
        map_file = LaunchConfiguration("map").perform(context)
        if not map_file:
            raise RuntimeError("pass map:=<file.yaml>, or slam:=true to map while navigating")
        actions += [
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                parameters=[params, {"yaml_filename": map_file}],
            ),
            Node(package="nav2_amcl", executable="amcl", name="amcl", parameters=[params]),
            lifecycle_manager("lifecycle_manager_localization", ["map_server", "amcl"]),
        ]

    for package, executable, remappings in NAVIGATION:
        actions.append(
            Node(
                package=package,
                executable=executable,
                name=executable,
                parameters=[params],
                remappings=remappings,
            )
        )
    actions.append(
        lifecycle_manager("lifecycle_manager_navigation", [node for _, node, _ in NAVIGATION])
    )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("map", default_value="", description="Map YAML file"),
            DeclareLaunchArgument("slam", default_value="false", description="Map while driving"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
            OpaqueFunction(function=navigation),
        ]
    )
