"""Interactive step controls in the terminal running ros2 launch."""
import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

KEYS = {
    "w": ("x", 1.0), "s": ("x", -1.0),
    "a": ("y", 1.0), "d": ("y", -1.0),
    "q": ("yaw", 1.0), "e": ("yaw", -1.0),
    "z": ("z", 1.0), "x": ("z", -1.0),
}


def key_to_twist(key):
    msg = Twist()
    if key == " ":
        return msg
    action = KEYS.get(key.lower())
    if action is None:
        return None
    axis, value = action
    if axis == "yaw":
        msg.angular.z = value
    else:
        setattr(msg.linear, axis, value)
    return msg


class Keyboard(Node):
    def __init__(self):
        super().__init__("keyboard_step_teleop")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.flight_clients = {name: self.create_client(Trigger, "/teleop/" + name)
                         for name in ("arm", "takeoff", "land")}

    def call(self, name, discovery_timeout=30.0, response_timeout=90.0):
        service = self.flight_clients[name]
        if not service.wait_for_service(timeout_sec=discovery_timeout):
            raise RuntimeError(f"Service /teleop/{name} is unavailable")
        future = service.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=response_timeout)
        if not future.done():
            raise RuntimeError(f"Service /teleop/{name} timed out")
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError(f"{name} failed: {response.message if response else 'no response'}")
        print(f"{name}: {response.message}", flush=True)

    def run(self, fd):
        print("Arming and taking off...", flush=True)
        self.call("arm")
        self.call("takeoff")
        print("W/S: forward/back | A/D: left/right | Q/E: turn left/right", flush=True)
        print("Z/X: up/down | Space: stop | P: land | Ctrl-C: exit", flush=True)
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            ready, _, _ = select.select([fd], [], [], 0.05)
            if not ready:
                continue
            key = os.read(fd, 1)
            if not key:
                break
            key = key.decode("utf-8", errors="ignore")
            if key.lower() == "p":
                self.call("land")
                print("Landed. Ctrl-C to exit.", flush=True)
                continue
            msg = key_to_twist(key)
            if msg is not None:
                self.pub.publish(msg)


def main(args=None):
    fd = None
    settings = None
    node = None
    try:
        # Open the controlling terminal before arming, not launch's stdin pipe.
        fd = os.open("/dev/tty", os.O_RDONLY | os.O_NONBLOCK)
        settings = termios.tcgetattr(fd)
        tty.setcbreak(fd)
        rclpy.init(args=args)
        node = Keyboard()
        node.run(fd)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f"Teleop startup/runtime failed: {exc}", file=sys.stderr, flush=True)
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if fd is not None:
            if settings is not None:
                termios.tcsetattr(fd, termios.TCSADRAIN, settings)
            os.close(fd)
