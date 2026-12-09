"""Smoke test of real INAV MSP parsing and the ROS telemetry publishers."""
import math
import socketserver
import struct
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float32, Int32MultiArray

from computer_vision_functionality.gps_node import GpsNode
from computer_vision_functionality.msp_telemetry_node import MspTelemetryNode


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        while True:
            request = self.request.recv(6)
            if not request:
                return
            if len(request) != 6:
                raise ValueError(f"Unexpected MSP request: {request!r}")
            code = request[4]
            if code == 106:
                payload = struct.pack("<BBiiHHH", 1, 10, 557550000, 376170000, 150, 0, 0)
            elif code == 102:
                payload = struct.pack("<9h", 1, 2, 3, 4, 5, 6, 7, 8, 9)
            elif code == 109:
                payload = struct.pack("<i", 1234)
            elif code == 110:
                payload = struct.pack("<BHHh", 120, 45, 80, 250)
            else:
                raise ValueError(f"Unexpected MSP code: {code}")
            checksum = len(payload) ^ code
            for value in payload:
                checksum ^= value
            self.request.sendall(b"$M>" + bytes([len(payload), code]) + payload + bytes([checksum]))


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    server = Server(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    rclpy.init(args=["--ros-args", "-p", f"msp_port:={server.server_address[1]}"])
    executor = SingleThreadedExecutor()
    gps = GpsNode()
    telemetry = MspTelemetryNode()
    subscriber = Node("msp_test_subscriber")
    received = {}
    subscriptions = []
    for topic, typ in [("/drone_sensors/gps", NavSatFix),
                       ("/drone_sensors/imu_raw", Int32MultiArray),
                       ("/drone_state/barometric_altitude", Float32),
                       ("/drone_state/battery_voltage", Float32),
                       ("/drone_state/battery_current", Float32),
                       ("/drone_state/battery_consumed_mah", Float32)]:
        subscriptions.append(subscriber.create_subscription(
            typ, topic, lambda msg, topic=topic: received.__setitem__(topic, msg),
            qos_profile_sensor_data))
    try:
        for node in (gps, telemetry, subscriber):
            executor.add_node(node)
        deadline = time.monotonic() + 10
        while len(received) < 6 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert len(received) == 6, f"Missing MSP topics: {received.keys()}"
        msg = received["/drone_sensors/gps"]
        assert msg.status.status == NavSatStatus.STATUS_FIX
        assert abs(msg.latitude - 55.755) < 1e-6
        assert abs(msg.longitude - 37.617) < 1e-6
        assert math.isnan(msg.altitude)
        assert list(received["/drone_sensors/imu_raw"].data) == list(range(1, 10))
        assert abs(received["/drone_state/barometric_altitude"].data - 12.34) < 1e-4
        assert abs(received["/drone_state/battery_voltage"].data - 12.0) < 1e-4
        assert abs(received["/drone_state/battery_current"].data - 2.5) < 1e-4
        assert abs(received["/drone_state/battery_consumed_mah"].data - 45) < 1e-4
        print("PASS: real INAV MSP -> GPS, IMU, altitude and power ROS topics")
    finally:
        executor.shutdown()
        gps.destroy_node()
        telemetry.destroy_node()
        subscriber.destroy_node()
        rclpy.shutdown()
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()