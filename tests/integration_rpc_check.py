"""Smoke test of real API clients, ROS nodes and a local fake simulator RPC."""
import socketserver
import struct
import threading
import time

import msgpack
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan, PointCloud2, Range
from geometry_msgs.msg import PoseStamped

from computer_vision_functionality.get_image_from_sim_node import ImageFromSimNode
from computer_vision_functionality.get_point_cloud_by_lidar_from_sim_node import LidarReaderNode
from computer_vision_functionality.scan_node import LaserScanNode
from computer_vision_functionality.telemetry_node import KinematicsNode
from computer_vision_functionality.range_node import RangeNode


FIELDS = [["x", 0, 7, 1], ["y", 4, 7, 1], ["z", 8, 7, 1],
          ["intensity", 12, 7, 1], ["ring", 16, 4, 1], ["return_type", 18, 2, 1],
          ["valid", 19, 2, 1], ["time_offset_ns", 20, 6, 1]]


def response(method, args):
    if isinstance(method, bytes):
        method = method.decode()
    if method == "getCameraCapture":
        return bytes(np.full((360, 480, 4), 128, dtype=np.uint8))
    if method == "getLidarPointCloud":
        raw = struct.pack("<ffffHBBI", 1.0, 2.0, 3.0, 0.5, 0, 0, 1, 0)
        return [True, "", 2, 0, 1, "lidar_test", 1, 0, 0, 1, 1, FIELDS,
                False, 24, 24, raw, True, 1, False, [0, 0, 0], [0, 0, 0, 1]]
    if method == "getLaserScan":
        return [float(i + 1) for i in range(args[4])]
    if method == "getKinematicsData":
        return {"location": [1.0, 2.0, 3.0], "orientation": [0.0, 0.0, 0.0, 1.0],
                "linear_velocity": [0.1, 0.2, 0.3], "angular_velocity": [0.0, 0.0, 0.0]}
    if method == "getRangefinderData":
        return 2.5
    if method == "ping":
        return True
    raise ValueError(method)


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        unpacker = msgpack.Unpacker(raw=False)
        while True:
            data = self.request.recv(1024 * 1024)
            if not data:
                return
            unpacker.feed(data)
            for request in unpacker:
                _, message_id, method, args = request
                try:
                    result = response(method, args)
                    reply = [1, message_id, None, result]
                except Exception as exc:
                    reply = [1, message_id, str(exc), None]
                self.request.sendall(msgpack.packb(reply, use_bin_type=True))


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    server = Server(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    rclpy.init(args=["--ros-args", "-p", f"port:={server.server_address[1]}",
                     "-p", "rate_hz:=5.0"])
    nodes = []
    executor = SingleThreadedExecutor()
    try:
        nodes = [ImageFromSimNode(), LidarReaderNode(), LaserScanNode(),
                 KinematicsNode(), RangeNode()]
        subscriber = Node("bridge_test_subscriber")
        nodes.append(subscriber)
        received = {}
        subscriptions = []
        for topic, typ in [("/drone_vision/image_from_sim", Image),
                           ("/drone_sensors/point_cloud", PointCloud2),
                           ("/drone_sensors/scan", LaserScan),
                           ("/drone_state/pose", PoseStamped),
                           ("/drone_sensors/range", Range)]:
            qos = 10 if typ in (Image, PoseStamped) else qos_profile_sensor_data
            subscriptions.append(subscriber.create_subscription(
                typ, topic, lambda msg, topic=topic: received.__setitem__(topic, msg), qos))
        for node in nodes:
            executor.add_node(node)
        deadline = time.monotonic() + 15
        while len(received) < 5 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        missing = {"/drone_vision/image_from_sim", "/drone_sensors/point_cloud",
                   "/drone_sensors/scan", "/drone_state/pose", "/drone_sensors/range"} - received.keys()
        assert not missing, f"No ROS messages on: {missing}"
        assert received["/drone_vision/image_from_sim"].encoding == "bgr8"
        assert received["/drone_sensors/point_cloud"].header.frame_id == "lidar_test"
        assert received["/drone_state/pose"].pose.position.x == 1.0
        assert received["/drone_sensors/range"].range == 2.5
        scan = received["/drone_sensors/scan"]
        assert scan.ranges[0] == 180.0 and scan.ranges[-1] == 1.0
        print("PASS: real API RPC -> five ROS sensor and telemetry topics")
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()