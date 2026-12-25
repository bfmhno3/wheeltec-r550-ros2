"""Follow a target. Launching only detects it; a `follow_object` goal starts the robot."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def laser_detector():
    return Node(package="r550_following", executable="laser_target_node", name="laser_target")


# Detectors that publish a pose for Nav2's following server.
POSE_DETECTORS = {"laser": laser_detector}


def following(context):
    target = LaunchConfiguration("target").perform(context)
    config = get_package_share_path("r550_following") / "config" / "following.yaml"
    if target not in POSE_DETECTORS:
        raise RuntimeError(f"unknown target '{target}', choose from {sorted(POSE_DETECTORS)}")
    return [
        POSE_DETECTORS[target](),
        Node(
            package="opennav_following",
            executable="opennav_following",
            name="following_server",
            parameters=[str(config)],
            remappings=[("cmd_vel", "cmd_vel/app")],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_following",
            parameters=[{"autostart": True, "node_names": ["following_server"]}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("target"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
            OpaqueFunction(function=following),
        ]
    )
