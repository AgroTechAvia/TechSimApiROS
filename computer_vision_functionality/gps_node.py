"""Read GPS over INAV MSP without starting the flight controller."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus
from inavmspapi import MultirotorControl
from inavmspapi.transmitter import TCPTransmitter


class GpsNode(Node):
    def __init__(self):
        super().__init__("gps_from_inav")
        for name, value in (("host_ip", "127.0.0.1"), ("msp_port", 5762),
                            ("rate_hz", 5.0), ("timeout_sec", 1.0),
                            ("topic", "/drone_sensors/gps"), ("frame_id", "gps")):
            self.declare_parameter(name, value)
        rate = float(self.get_parameter("rate_hz").value)
        timeout = float(self.get_parameter("timeout_sec").value)
        if not math.isfinite(rate) or rate <= 0 or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("rate_hz and timeout_sec must be positive and finite")
        self.transmitter = None
        self.control = None
        self.last_error = None
        self.pub = self.create_publisher(NavSatFix, self.get_parameter("topic").value,
                                         qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self.poll)

    def close_connection(self):
        if self.transmitter is not None:
            # inavmspapi 1.1.0 TCPTransmitter.disconnect() misspells socket.close.
            self.transmitter.tcp_client.close()
        self.transmitter = None
        self.control = None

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
            code = MultirotorControl.MSPCodes["MSP_RAW_GPS"]
            if not self.control.send_RAW_msg(code, data=[]):
                raise ConnectionError("Could not request MSP GPS")
            response = self.control.receive_msg()
            if response["code"] != code or self.control.process_recv_data(response) < 0:
                raise RuntimeError("Invalid MSP GPS response")
            gps = self.control.GPS_DATA
            msg = NavSatFix()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.get_parameter("frame_id").value
            msg.status.service = NavSatStatus.SERVICE_GPS
            has_fix = bool(gps["fix"])
            msg.status.status = NavSatStatus.STATUS_FIX if has_fix else NavSatStatus.STATUS_NO_FIX
            msg.latitude = float(gps["lat"]) / 1e7 if has_fix else math.nan
            msg.longitude = float(gps["lon"]) / 1e7 if has_fix else math.nan
            # MSP altitude datum is not specified; ROS expects height above WGS-84.
            msg.altitude = math.nan
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            self.pub.publish(msg)
            if self.last_error is not None:
                self.get_logger().info("MSP GPS available again")
                self.last_error = None
        except Exception as exc:
            self.close_connection()
            error = f"{type(exc).__name__}: {exc}"
            if error != self.last_error:
                self.get_logger().warning(f"MSP GPS read failed: {error}")
                self.last_error = error

    def destroy_node(self):
        self.close_connection()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GpsNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()