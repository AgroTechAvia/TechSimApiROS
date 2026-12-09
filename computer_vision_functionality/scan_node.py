"""Publish the simulator 1.2 rotating lidar as a ROS LaserScan."""
import math
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from .common import SimulatorNode, run_node


def simulator_scan_angles(angle_min, angle_max, count):
    """Translate requested ROS FLU angles to simulator 1.2's trace angles.

    The simulator advances twice before the first trace and traces clockwise in
    the UE coordinate system. Reverse the returned measurements for ROS FLU.
    """
    step = (angle_max - angle_min) / (count - 1)
    return -angle_max - 2 * step, -angle_min - 2 * step


class LaserScanNode(SimulatorNode):
    def __init__(self):
        super().__init__("laser_scan_from_sim")
        for name, value in (("topic", "/drone_sensors/scan"), ("frame_id", "laser_scan"),
                            ("angle_min", -math.pi / 2), ("angle_max", math.pi / 2),
                            ("range_min", 0.1), ("range_max", 30.0),
                            ("num_ranges", 180)):
            self.declare_parameter(name, value)
        if self.get_parameter("num_ranges").value < 2:
            raise ValueError("num_ranges must be at least 2")
        self.pub = self.create_publisher(LaserScan, self.get_parameter("topic").value,
                                         qos_profile_sensor_data)
        self.create_timer(self.period, self.poll)

    def publish_data(self):
        p = lambda n: self.get_parameter(n).value
        count = p("num_ranges")
        if count < 2 or p("angle_min") >= p("angle_max"):
            raise ValueError("Invalid laser scan angles or ray count")
        sim_min, sim_max = simulator_scan_angles(p("angle_min"), p("angle_max"), count)
        ranges = self.client.get_laser_scan(
            angle_min=sim_min, angle_max=sim_max,
            range_min=p("range_min"), range_max=p("range_max"),
            num_ranges=count, is_clear=True)
        if len(ranges) != count:
            if not getattr(self, "waiting_for_scan", False):
                self.get_logger().info("Waiting for a complete laser scan")
                self.waiting_for_scan = True
            return
        self.waiting_for_scan = False
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = p("frame_id")
        msg.angle_min = float(p("angle_min"))
        msg.angle_max = float(p("angle_max"))
        msg.angle_increment = (msg.angle_max - msg.angle_min) / (count - 1)
        msg.range_min = float(p("range_min"))
        msg.range_max = float(p("range_max"))
        msg.ranges = [float(x) for x in reversed(ranges)]
        self.pub.publish(msg)


def main(args=None):
    run_node(LaserScanNode, args)