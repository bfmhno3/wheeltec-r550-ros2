"""Follow a target. Launching only detects it: a `follow_object` goal, or for a line the
`line_follower/enable` service, starts the robot."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def laser_detector():
    return Node(package="r550_following", executable="laser_target_node", name="laser_target")


def aruco_detector():
    return Node(
        package="aruco_ros",
        executable="single",
        name="aruco_single",
        parameters=[
            {
                "image_is_rectified": False,
                "marker_size": 0.1,
                "marker_id": 582,
                "camera_frame": "camera_optical_frame",
                "marker_frame": "aruco_marker",
            }
        ],
        remappings=[
            ("/image", "camera/image_raw"),
            ("/camera_info", "camera/camera_info"),
            ("aruco_single/pose", "follow/aruco/pose"),
        ],
    )


def visual_detector():
    return Node(package="r550_following", executable="visual_target_node", name="visual_target")


# Detectors that publish a pose for Nav2's following server.
POSE_DETECTORS = {"laser": laser_detector, "aruco": aruco_detector, "visual": visual_detector}


def line_follower():
    return Node(package="r550_following", executable="line_follower_node", name="line_follower")


def following(context):
    target = LaunchConfiguration("target").perform(context)
    config = get_package_share_path("r550_following") / "config" / "following.yaml"
    # The line follower drives by itself once `line_follower/enable` is called.
    if target == "line":
        return [line_follower()]
    if target not in POSE_DETECTORS:
        choices = sorted([*POSE_DETECTORS, "line"])
        raise RuntimeError(f"unknown target '{target}', choose from {choices}")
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
