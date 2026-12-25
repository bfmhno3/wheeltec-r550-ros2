"""Recording and replaying waypoints against a fake Nav2."""

import os
import tempfile
import threading
import time

import launch_pytest
import pytest
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from launch_ros.actions import Node
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage

ROUTE = os.path.join(tempfile.mkdtemp(), "route.yaml")


@launch_pytest.fixture
def route_launch():
    node = Node(
        package="r550_navigation",
        executable="route_node",
        parameters=[{"file": ROUTE, "mode": "waypoints", "loops": 2}],
    )
    return LaunchDescription([node, ReadyToTest()])


@pytest.mark.launch(fixture=route_launch)
def test_record_and_replay():
    rclpy.init()
    node = rclpy.create_node("test_route")
    goals = []

    def execute(handle):
        goals.append(handle.request)
        handle.succeed()
        return FollowWaypoints.Result()

    ActionServer(node, FollowWaypoints, "follow_waypoints", execute)
    tf = node.create_publisher(TFMessage, "/tf", 10)
    position = [0.0]

    def publish_pose():
        transform = TransformStamped()
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.header.frame_id = "map"
        transform.child_frame_id = "base_footprint"
        transform.transform.translation.x = position[0]
        tf.publish(TFMessage(transforms=[transform]))

    node.create_timer(0.02, publish_pose)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    def call(service_type, name, request):
        client = node.create_client(service_type, name)
        assert client.wait_for_service(timeout_sec=10.0)
        future = client.call_async(request)
        deadline = time.monotonic() + 10.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        return future.result()

    def saved_x():
        with open(ROUTE) as file:
            return [pose[0] for pose in yaml.safe_load(file)["poses"]]

    try:
        # Without a file there is nothing to replay.
        assert not call(SetBool, "route/replay", SetBool.Request(data=True)).success
        time.sleep(1.0)
        assert call(Trigger, "route/add_waypoint", Trigger.Request()).success
        position[0] = 1.0
        time.sleep(0.5)
        assert call(Trigger, "route/add_waypoint", Trigger.Request()).success
        assert saved_x() == pytest.approx([0.0, 1.0])

        assert call(SetBool, "route/replay", SetBool.Request(data=True)).success
        deadline = time.monotonic() + 10.0
        while not goals and time.monotonic() < deadline:
            time.sleep(0.05)
        assert [pose.pose.position.x for pose in goals[0].poses] == pytest.approx([0.0, 1.0])
        assert goals[0].number_of_loops == 2

        # Recording replaces the route with a pose every 5 cm.
        assert call(SetBool, "route/record", SetBool.Request(data=True)).success
        assert not call(SetBool, "route/replay", SetBool.Request(data=True)).success
        for step in range(1, 4):
            position[0] = 1.0 + 0.1 * step
            time.sleep(0.4)
        assert call(SetBool, "route/record", SetBool.Request(data=False)).success
        assert saved_x() == pytest.approx([1.0, 1.1, 1.2, 1.3])
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
