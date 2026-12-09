"""ROS services and cmd_vel against an in-process fake flight client."""
import math
import threading
import time
from unittest.mock import patch

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger


class FakeFlight:
    instance = None
    def __init__(self, **kwargs):
        FakeFlight.instance = self
        self.calls = []
        self.armed = False
        self._image_processing_timer = type("Timer", (), {"interval": 0.1})()

    def connect(self, *args, **kwargs):
        self.calls.append(("connect", args, kwargs))

    def disconnect(self):
        self.calls.append(("disconnect",))

    def armDrone(self):
        self.armed = True
        return True

    def getArm(self):
        return self.armed

    def takeoff(self):
        return True

    def boarding(self):
        return True

    def getOdomOpticflow(self):
        return [2.0, -3.0, 1.0]

    def getRPY(self):
        return [0.0, 0.0, 0.5]

    def go_to_xy(self, frame, x, y, max_speed):
        self.calls.append(("xy", frame, x, y, max_speed))
        return True

    def setHeight(self, height):
        self.calls.append(("height", height))
        return True

    def setYaw(self, yaw):
        self.calls.append(("yaw", yaw))
        return True

    def abort(self):
        self.calls.append(("abort",))


def main():
    rclpy.init()
    with patch("agrotechsimapi.HighLevelSimClient", FakeFlight):
        from computer_vision_functionality.teleop_node import TeleopNode
        flight = TeleopNode()
    executor = SingleThreadedExecutor()
    executor.add_node(flight)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    client_node = Node("teleop_integration_check")
    pub = client_node.create_publisher(Twist, "/cmd_vel", 10)
    try:
        for name in ("/teleop/arm", "/teleop/takeoff"):
            service = client_node.create_client(Trigger, name)
            assert service.wait_for_service(timeout_sec=5)
            future = service.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(client_node, future, timeout_sec=5)
            assert future.result() is not None and future.result().success
        deadline = time.monotonic() + 5
        while pub.get_subscription_count() < 1 and time.monotonic() < deadline:
            time.sleep(0.05)
        assert pub.get_subscription_count() >= 1
        for kind in ("xy", "height", "yaw"):
            msg = Twist()
            if kind == "xy": msg.linear.x = 1.0
            elif kind == "height": msg.linear.z = 1.0
            else: msg.angular.z = 1.0
            pub.publish(msg)
            deadline = time.monotonic() + 5
            while not any(call[0] == kind for call in FakeFlight.instance.calls) and time.monotonic() < deadline:
                rclpy.spin_once(client_node, timeout_sec=0.1)
            assert any(call[0] == kind for call in FakeFlight.instance.calls), kind
            while flight.control.busy and time.monotonic() < deadline:
                time.sleep(0.01)
        calls = FakeFlight.instance.calls
        assert ("xy", "base_link", 0.25, 0.0, 0.5) in calls
        assert ("height", 1.25) in calls
        assert any(c[0] == "yaw" and math.isclose(c[1], -0.5-math.radians(10)) for c in calls)
        print("PASS: ROS services and cmd_vel drive fake body-relative XY, height and yaw API calls")
    finally:
        executor.shutdown()
        thread.join(timeout=3)
        client_node.destroy_node()
        flight.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
