"""Read INAV MSP sensor telemetry without issuing control commands."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32, Int32MultiArray
from inavmspapi import MultirotorControl
from inavmspapi.transmitter import TCPTransmitter


class MspTelemetryNode(Node):
    def __init__(self):
        super().__init__("msp_telemetry")
        for name, value in (("host_ip", "127.0.0.1"), ("msp_port", 5762),
                            ("rate_hz", 5.0), ("timeout_sec", 1.0)):
            self.declare_parameter(name, value)
        rate = float(self.get_parameter("rate_hz").value)
        timeout = float(self.get_parameter("timeout_sec").value)
        if not math.isfinite(rate) or rate <= 0 or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("rate_hz and timeout_sec must be positive and finite")
        self.transmitter = None
        self.control = None
        self.last_error = None
        self.imu_pub = self.create_publisher(Int32MultiArray, "/drone_sensors/imu_raw",
                                             qos_profile_sensor_data)
        self.altitude_pub = self.create_publisher(Float32, "/drone_state/barometric_altitude",
                                                  qos_profile_sensor_data)
        self.voltage_pub = self.create_publisher(Float32, "/drone_state/battery_voltage",
                                                 qos_profile_sensor_data)
        self.current_pub = self.create_publisher(Float32, "/drone_state/battery_current",
                                                 qos_profile_sensor_data)
        self.consumption_pub = self.create_publisher(Float32, "/drone_state/battery_consumed_mah",
                                                     qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self.poll)

    def close_connection(self):
        if self.transmitter is not None:
            self.transmitter.tcp_client.close()
        self.transmitter = None
        self.control = None

    def request(self, name):
        code = MultirotorControl.MSPCodes[name]
        if not self.control.send_RAW_msg(code, data=[]):
            raise ConnectionError(f"Could not request {name}")
        reply = self.control.receive_msg()
        if name == "MSP_ANALOG":
            # INAV uses a 7-byte analog payload; other variants use 9.
            self.control.INAV = len(reply.get("dataView", b"")) == 7
        if reply["code"] != code or self.control.process_recv_data(reply) < 0:
            raise RuntimeError(f"Invalid {name} response")

    @staticmethod
    def scalar(value):
        msg = Float32()
        msg.data = float(value)
        return msg

    def poll(self):
        try:
            if self.control is None:
                addr = (self.get_parameter("host_ip").value,
                        int(self.get_parameter("msp_port").value))
                self.transmitter = TCPTransmitter(addr)
                self.transmitter.tcp_client.settimeout(
                    float(self.get_parameter("timeout_sec").value))
                self.transmitter.connect()
                if not self.transmitter.is_connect:
                    raise ConnectionError(f"Cannot connect to MSP at {addr}")
                self.control = MultirotorControl(self.transmitter)
            self.request("MSP_RAW_IMU")
            sensors = self.control.SENSOR_DATA
            imu = Int32MultiArray()
            imu.data = [int(value) for name in ("accelerometer", "gyroscope", "magnetometer")
                        for value in sensors[name]]
            self.imu_pub.publish(imu)
            self.request("MSP_ALTITUDE")
            self.altitude_pub.publish(self.scalar(sensors["altitude"]))
            self.request("MSP_ANALOG")
            analog = self.control.ANALOG
            self.voltage_pub.publish(self.scalar(analog["voltage"]))
            self.current_pub.publish(self.scalar(analog["amperage"]))
            self.consumption_pub.publish(self.scalar(analog["mAhdrawn"]))
            if self.last_error is not None:
                self.get_logger().info("MSP telemetry available again")
                self.last_error = None
        except Exception as exc:
            self.close_connection()
            error = f"{type(exc).__name__}: {exc}"
            if error != self.last_error:
                self.get_logger().warning(f"MSP telemetry read failed: {error}")
                self.last_error = error

    def destroy_node(self):
        self.close_connection()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MspTelemetryNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()