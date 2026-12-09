"""Publish rangefinder measurements and radar distances."""
import math
from sensor_msgs.msg import Range
from std_msgs.msg import Float32
from rclpy.qos import qos_profile_sensor_data
from .common import SimulatorNode, run_node


class RangeNode(SimulatorNode):
    def __init__(self):
        super().__init__("range_from_sim")
        for name, value in (("sensor_type", "rangefinder"), ("sensor_id", 0),
                            ("topic", "/drone_sensors/range"), ("frame_id", "range"),
                            ("range_min", 0.15), ("range_max", 10.0),
                            ("field_of_view", math.radians(45.0))):
            self.declare_parameter(name, value)
        self.sensor_type = self.get_parameter("sensor_type").value
        if self.sensor_type not in ("rangefinder", "radar"):
            raise ValueError("sensor_type must be rangefinder or radar")
        # Range has no radar radiation type; use a scalar distance for radar.
        self.pub = self.create_publisher(
            Range if self.sensor_type == "rangefinder" else Float32,
            self.get_parameter("topic").value, qos_profile_sensor_data)
        self.create_timer(self.period, self.poll)

    def publish_data(self):
        p = lambda n: self.get_parameter(n).value
        if self.sensor_type == "radar":
            distance = self.client.get_radar_point(
                radar_id=p("sensor_id"), base_angle=math.degrees(p("field_of_view")),
                range_min=p("range_min"), range_max=p("range_max"), is_clear=True)
            msg = Float32()
            msg.data = float(distance) if distance > 0 else math.nan
        else:
            distance = self.client.get_range_data(
                rangefinder_id=p("sensor_id"), range_min=p("range_min"),
                range_max=p("range_max"), is_clear=True)
            msg = Range()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = p("frame_id")
            msg.radiation_type = Range.INFRARED
            msg.field_of_view = float(p("field_of_view"))
            msg.min_range = float(p("range_min"))
            msg.max_range = float(p("range_max"))
            # Simulator returns -1 for no hit and 0 for an unavailable sensor.
            msg.range = float(distance) if distance > 0 else math.nan
        self.pub.publish(msg)


def main(args=None):
    run_node(RangeNode, args)