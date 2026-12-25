"""Start the drivers, state estimation and command arbitration of the robot."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    config = get_package_share_path("r550_bringup") / "config"
    description = get_package_share_path("r550_description") / "launch" / "description.launch.py"

    def parameters(name):
        return str(config / name)

    def when(argument):
        return IfCondition(LaunchConfiguration(argument))

    arguments = [
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("base_port", default_value="/dev/r550_controller"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/r550_lidar"),
        DeclareLaunchArgument("lidar", default_value="true", description="Start the N10 driver"),
        DeclareLaunchArgument("camera", default_value="true", description="Start the USB camera"),
        DeclareLaunchArgument("joy", default_value="false", description="Drive with a gamepad"),
        DeclareLaunchArgument(
            "web_video", default_value="false", description="Serve the camera over HTTP"
        ),
    ]
    return LaunchDescription(
        [
            *arguments,
            SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(description))),
            Node(
                package="r550_base",
                executable="base_node",
                name="base",
                parameters=[parameters("robot.yaml"), {"port": LaunchConfiguration("base_port")}],
            ),
            Node(
                package="r550_lidar",
                executable="n10_node",
                name="n10",
                parameters=[parameters("robot.yaml"), {"port": LaunchConfiguration("lidar_port")}],
                condition=when("lidar"),
            ),
            Node(
                package="usb_cam",
                executable="usb_cam_node_exe",
                name="usb_cam",
                namespace="camera",
                parameters=[parameters("camera.yaml")],
                condition=when("camera"),
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="camera_optical_frame_publisher",
                arguments=[
                    "--roll",
                    "-1.5707963",
                    "--yaw",
                    "-1.5707963",
                    "--frame-id",
                    "camera_link",
                    "--child-frame-id",
                    "camera_optical_frame",
                ],
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                parameters=[parameters("ekf.yaml")],
                remappings=[("odometry/filtered", "odom")],
            ),
            Node(
                package="twist_mux",
                executable="twist_mux",
                name="autonomy_mux",
                parameters=[parameters("mux.yaml")],
                remappings=[("cmd_vel_out", "cmd_vel/autonomy_raw")],
            ),
            Node(
                package="nav2_collision_monitor",
                executable="collision_monitor",
                name="collision_monitor",
                parameters=[parameters("collision_monitor.yaml")],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_safety",
                parameters=[{"autostart": True, "node_names": ["collision_monitor"]}],
            ),
            Node(
                package="twist_mux",
                executable="twist_mux",
                name="twist_mux",
                parameters=[parameters("mux.yaml")],
                remappings=[("cmd_vel_out", "cmd_vel")],
            ),
            Node(package="joy", executable="joy_node", condition=when("joy")),
            Node(
                package="teleop_twist_joy",
                executable="teleop_node",
                name="teleop_twist_joy",
                parameters=[parameters("joy.yaml")],
                remappings=[("cmd_vel", "cmd_vel/teleop")],
                condition=when("joy"),
            ),
            Node(
                package="web_video_server",
                executable="web_video_server",
                condition=when("web_video"),
            ),
        ]
    )
