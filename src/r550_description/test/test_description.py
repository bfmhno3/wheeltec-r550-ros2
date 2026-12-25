import time
import xml.etree.ElementTree as ET

import launch_pytest
import pytest
import rclpy
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_pytest.actions import ReadyToTest
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage


def test_meshes_exist():
    urdf = get_package_share_path("r550_description") / "urdf" / "r550.urdf"
    filenames = {mesh.get("filename") for mesh in ET.parse(urdf).iter("mesh")}
    assert filenames
    for filename in filenames:
        assert filename.startswith("package://"), filename
        package, path = filename.removeprefix("package://").split("/", 1)
        assert (get_package_share_path(package) / path).is_file(), filename


@launch_pytest.fixture
def description_launch():
    launch_file = get_package_share_path("r550_description") / "launch" / "description.launch.py"
    return LaunchDescription(
        [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_file))),
            ReadyToTest(),
        ]
    )


@pytest.mark.launch(fixture=description_launch)
def test_static_frames():
    expected = {
        ("base_footprint", "base_link"),
        ("base_link", "lidar_link"),
        ("base_link", "camera_link"),
    }
    frames = set()

    def on_transforms(message):
        frames.update((t.header.frame_id, t.child_frame_id) for t in message.transforms)

    rclpy.init()
    node = rclpy.create_node("test_static_frames")
    try:
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(TFMessage, "/tf_static", on_transforms, qos)
        deadline = time.monotonic() + 10.0
        while not expected <= frames and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert expected <= frames
    finally:
        node.destroy_node()
        rclpy.shutdown()
