"""Shared by the Gazebo tests: the launch description and a node that observes and drives."""

import math
import os
import tempfile
import time

import rclpy
from ament_index_python.packages import get_package_share_path
from geometry_msgs.msg import PoseStamped, TwistStamped
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav2_msgs.action import FollowObject, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener


def include(package, launch_file, **arguments):
    path = get_package_share_path(package) / "launch" / launch_file
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)),
        launch_arguments={key: str(value) for key, value in arguments.items()}.items(),
    )


def simulation(**arguments):
    port = os.path.join(tempfile.mkdtemp(), "controller")
    return include(
        "r550_simulation", "simulation.launch.py", headless="true", port=port, **arguments
    )


def yaw_of(orientation):
    return 2.0 * math.atan2(orientation.z, orientation.w)


class Robot:
    """A test node on simulation time. `truth` is the pose Gazebo reports, in the world."""

    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node(
            "sim_test", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.truth = None
        self.node.create_subscription(Odometry, "sim/odom", self.on_truth, 10)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node)
        self.publishers = {}

    def on_truth(self, message):
        self.truth = message

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def pose(self):
        position = self.truth.pose.pose.position
        return position.x, position.y, yaw_of(self.truth.pose.pose.orientation)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait(self, condition, timeout_s):
        """Spins until `condition()` is truthy, at most `timeout_s` of wall time."""
        deadline = time.monotonic() + timeout_s
        while not (result := condition()) and time.monotonic() < deadline:
            self.spin()
        return result

    def publish(self, topic, vx=0.0, vy=0.0, wz=0.0):
        if topic not in self.publishers:
            self.publishers[topic] = self.node.create_publisher(TwistStamped, topic, 10)
        command = TwistStamped()
        command.header.stamp = self.node.get_clock().now().to_msg()
        command.header.frame_id = "base_footprint"
        command.twist.linear.x = vx
        command.twist.linear.y = vy
        command.twist.angular.z = wz
        self.publishers[topic].publish(command)

    def drive(self, seconds, topic="cmd_vel/teleop", until=lambda: False, **velocity):
        """Publishes a velocity at 20 Hz for `seconds` of simulation time or until `until()`."""
        start = self.now()
        next_publish = start
        wall_deadline = time.monotonic() + 5 * seconds + 10
        while self.now() - start < seconds and not until() and time.monotonic() < wall_deadline:
            if self.now() >= next_publish:
                self.publish(topic, **velocity)
                next_publish += 0.05
            self.spin()

    def sleep(self, seconds):
        """Lets `seconds` of simulation time pass."""
        end = self.now() + seconds
        assert self.wait(lambda: self.now() >= end, 5 * seconds + 10)


def navigate(robot, x, y, timeout_s):
    """Sends a NavigateToPose goal and returns its status, or None after `timeout_s` of sim time."""
    client = ActionClient(robot.node, NavigateToPose, "navigate_to_pose")
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    assert client.wait_for_server(timeout_sec=60.0)

    def send():
        # Goals are rejected until Nav2 is active.
        future = client.send_goal_async(goal)
        robot.wait(future.done, 10.0)
        if future.done() and future.result().accepted:
            return future.result()
        deadline = time.monotonic() + 1.0
        robot.wait(lambda: time.monotonic() > deadline, 2.0)
        return None

    handle = robot.wait(send, 90.0)
    assert handle, "goal never accepted"
    result = handle.get_result_async()
    end = robot.now() + timeout_s
    robot.wait(lambda: result.done() or robot.now() > end, 5 * timeout_s)
    return result.result().status if result.done() else None


def follow(robot, target):
    """Sends a FollowObject goal for `follow/<target>/pose` once the detector sees the target."""
    topic = f"follow/{target}/pose"
    poses = []
    robot.node.create_subscription(PoseStamped, topic, poses.append, 1)
    client = ActionClient(robot.node, FollowObject, "follow_object")
    assert client.wait_for_server(timeout_sec=60.0)
    assert robot.wait(lambda: poses, 90.0), f"no {target} target detected"

    def send():
        # Goals are rejected until the server is active.
        future = client.send_goal_async(FollowObject.Goal(pose_topic=topic))
        robot.wait(future.done, 10.0)
        return future.result() if future.done() and future.result().accepted else None

    assert robot.wait(send, 60.0), "goal never accepted"
