"""The assistant against a fake language model service."""

import json
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import launch_pytest
import pytest
import rclpy
from geometry_msgs.msg import TwistStamped
from launch import LaunchDescription
from launch_pytest.actions import ReadyToTest
from launch_ros.actions import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

# Replies as (status, body) and the requests the service received.
REPLIES = queue.Queue()
REQUESTS = []


class Handler(BaseHTTPRequestHandler):
    def do_POST(self):
        body = self.rfile.read(int(self.headers["Content-Length"]))
        REQUESTS.append(json.loads(body))
        status, reply = REPLIES.get(timeout=10)
        self.send_response(status)
        self.send_header("Content-Length", str(len(reply)))
        self.end_headers()
        self.wfile.write(reply)

    def log_message(self, *args):
        pass


SERVER = ThreadingHTTPServer(("127.0.0.1", 0), Handler)


def message(content=None, tool=None, arguments=None):
    reply = {"role": "assistant", "content": content}
    if tool:
        function = {"name": tool, "arguments": json.dumps(arguments or {})}
        reply["tool_calls"] = [{"id": "call", "type": "function", "function": function}]
    return 200, json.dumps({"choices": [{"message": reply}]}).encode()


@launch_pytest.fixture
def assistant_launch():
    node = Node(
        package="r550_assistant",
        executable="assistant_node",
        parameters=[{"base_url": f"http://127.0.0.1:{SERVER.server_port}/v1"}],
        additional_env={"R550_LLM_API_KEY": "test-key", "no_proxy": "127.0.0.1"},
    )
    return LaunchDescription([node, ReadyToTest()])


@pytest.mark.launch(fixture=assistant_launch)
def test_assistant():
    threading.Thread(target=SERVER.serve_forever, daemon=True).start()
    rclpy.init()
    node = rclpy.create_node("test_assistant")
    commands = []
    responses = []
    try:
        node.create_subscription(TwistStamped, "cmd_vel/app", commands.append, 100)
        node.create_subscription(String, "assistant/response", responses.append, 10)
        requests = node.create_publisher(String, "assistant/request", 10)
        cancel = node.create_client(Trigger, "assistant/cancel")

        def spin_until(condition, timeout_s=10.0):
            deadline = time.monotonic() + timeout_s
            while not condition() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
            return condition()

        assert cancel.wait_for_service(timeout_sec=10.0)
        assert spin_until(
            lambda: (
                requests.get_subscription_count() == 1
                and node.count_publishers("cmd_vel/app") == 1
                and node.count_publishers("assistant/response") == 1
            )
        )
        time.sleep(0.5)

        def ask(text, *replies):
            commands.clear()
            responses.clear()
            REQUESTS.clear()
            for reply in replies:
                REPLIES.put(reply)
            requests.publish(String(data=text))

        def answer():
            assert spin_until(lambda: responses)
            return responses[0].data

        # Velocities are clamped and the movement ends with zero.
        ask(
            "go",
            message(tool="move", arguments={"vx": 5, "wz": -7, "duration_s": 0.5}),
            message("moved"),
        )
        assert answer() == "moved"
        spin_until(lambda: False, 0.3)
        assert max(c.twist.linear.x for c in commands) == pytest.approx(0.3)
        assert min(c.twist.angular.z for c in commands) == pytest.approx(-1.0)
        assert commands[-1].twist.linear.x == 0.0
        assert REQUESTS[1]["messages"][-1] == {
            "role": "tool",
            "tool_call_id": "call",
            "content": "done",
        }

        # Nothing outside the allow-list moves the robot.
        for tool, arguments in [
            ("launch_missiles", {}),
            ("move", {"vx": "fast", "duration_s": 1}),
            ("move", {"vx": 0.1}),
            ("navigate_to", {"place": "moon"}),
        ]:
            ask("do it", message(tool=tool, arguments=arguments), message("refused"))
            assert answer() == "refused"
            spin_until(lambda: False, 0.2)
            assert not commands, tool
            assert REQUESTS[1]["messages"][-1]["content"].startswith("error:"), tool

        # Cancelling stops a long movement.
        ask("go far", message(tool="move", arguments={"vx": 0.2, "duration_s": 5}))
        assert spin_until(lambda: commands)
        ask_again = String(data="hello")
        requests.publish(ask_again)
        assert answer().startswith("busy")
        responses.clear()
        future = cancel.call_async(Trigger.Request())
        start = time.monotonic()
        assert spin_until(lambda: commands[-1].twist.linear.x == 0.0, 0.5)
        assert answer() == "cancelled"
        spin_until(lambda: False, 0.5)
        assert future.done()
        assert commands[-1].twist.linear.x == 0.0
        assert time.monotonic() - start < 3.0

        # A broken service gives an answer, not a crash.
        ask("hi", (500, b"oops"))
        assert answer() == "error: HTTP 500"
        ask("hi", (200, b"not json"))
        assert answer() == "error: malformed reply"
        ask("hi", message("still alive"))
        assert answer() == "still alive"
        # The history was reset by the cancel: only the last exchange precedes this request.
        assert [m["content"] for m in REQUESTS[0]["messages"][1:]] == ["hi"]
    finally:
        SERVER.shutdown()
        node.destroy_node()
        rclpy.shutdown()
