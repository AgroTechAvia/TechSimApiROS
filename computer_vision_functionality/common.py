"""Shared connection and lifecycle helpers for simulator sensor nodes."""
import math
import time

import rclpy
from rclpy.node import Node
from agrotechsimapi import SimClient


class SimulatorNode(Node):
    def __init__(self, name, default_rate_hz=10.0):
        super().__init__(name)
        self.declare_parameter("host_ip", "127.0.0.1")
        self.declare_parameter("port", 8080)
        self.declare_parameter("rate_hz", default_rate_hz)
        self.declare_parameter("reconnect_delay_sec", 2.0)
        rate = float(self.get_parameter("rate_hz").value)
        delay = float(self.get_parameter("reconnect_delay_sec").value)
        if not math.isfinite(rate) or rate <= 0 or not math.isfinite(delay) or delay <= 0:
            raise ValueError("rate_hz and reconnect_delay_sec must be positive and finite")
        self.period = 1.0 / rate
        self.reconnect_delay = delay
        self.client = None
        self.next_attempt = 0.0
        self._last_error = None

    def close_client(self):
        if self.client is not None:
            try:
                # close_connection() first pings and can block on a broken transport.
                self.client.rpc_client.close()
            except Exception:
                pass
            self.client = None

    def poll(self):
        if time.monotonic() < self.next_attempt:
            return
        try:
            if self.client is None:
                self.client = SimClient(
                    address=self.get_parameter("host_ip").value,
                    port=int(self.get_parameter("port").value),
                )
            self.publish_data()
            if self._last_error is not None:
                self.get_logger().info("Simulator data available again")
                self._last_error = None
        except Exception as exc:
            self.close_client()
            self.next_attempt = time.monotonic() + self.reconnect_delay
            message = f"{type(exc).__name__}: {exc}"
            if message != self._last_error:
                self.get_logger().warning(f"Simulator read failed: {message}")
                self._last_error = message

    def destroy_node(self):
        self.close_client()
        return super().destroy_node()


def run_node(node_type, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = node_type()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()