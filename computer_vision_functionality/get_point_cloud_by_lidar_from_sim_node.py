"""Publish the API's native 3D lidar payload as ROS PointCloud2."""
import math
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from rclpy.qos import qos_profile_sensor_data

from .common import SimulatorNode, run_node


def point_cloud_message(cloud, stamp, frame_id):
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id or cloud.frame_id
    msg.height = cloud.channel_count
    msg.width = cloud.points_per_channel
    msg.fields = [
        PointField(name=str(field["name"]), offset=int(field["offset"]),
                   datatype=int(field["datatype"]), count=int(field["count"]))
        for field in cloud.fields
    ]
    msg.is_bigendian = cloud.is_bigendian
    msg.point_step = cloud.point_step
    msg.row_step = cloud.row_step
    msg.data = cloud.data
    msg.is_dense = cloud.is_dense
    return msg


class LidarReaderNode(SimulatorNode):
    def __init__(self):
        super().__init__("point_cloud_from_sim", default_rate_hz=5.0)
        for name, value in (
            ("frame_id", ""), ("topic", "/drone_sensors/point_cloud"),
            ("publish_sensor_tf", False), ("parent_frame_id", "base_link"),
            ("angle_below_zero", math.radians(15.0)),
            ("angle_above_zero", math.radians(15.0)),
            ("range_min", 0.1), ("range_max", 100.0),
            ("channel_count", 16), ("points_per_channel", 512),
            ("is_get_color", False),
        ):
            self.declare_parameter(name, value)
        self.pub = self.create_publisher(PointCloud2, self.get_parameter("topic").value,
                                         qos_profile_sensor_data)
        self.broadcaster = TransformBroadcaster(self) if self.get_parameter("publish_sensor_tf").value else None
        self.create_timer(self.period, self.poll)

    def publish_data(self):
        names = ("angle_below_zero", "angle_above_zero", "range_min", "range_max",
                 "channel_count", "points_per_channel", "is_get_color")
        cloud = self.client.get_lidar_point_cloud(
            **{name: self.get_parameter(name).value for name in names})
        # Simulator timestamps may use another clock domain; ROS receipt time is explicit.
        stamp = self.get_clock().now().to_msg()
        frame = self.get_parameter("frame_id").value or cloud.frame_id
        self.pub.publish(point_cloud_message(cloud, stamp, frame))
        if self.broadcaster is not None:
            if cloud.schema_version < 2:
                self.get_logger().warning("Simulator did not provide the lidar mounting transform")
                return
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.get_parameter("parent_frame_id").value
            transform.child_frame_id = frame
            (transform.transform.translation.x, transform.transform.translation.y,
             transform.transform.translation.z) = [float(v) for v in cloud.sensor_position_body]
            (transform.transform.rotation.x, transform.transform.rotation.y,
             transform.transform.rotation.z, transform.transform.rotation.w) = [float(v) for v in cloud.sensor_orientation_body]
            self.broadcaster.sendTransform(transform)
        if cloud.acquisition_deadline_missed:
            self.get_logger().warning("3D lidar acquisition deadline missed")


def main(args=None):
    run_node(LidarReaderNode, args)