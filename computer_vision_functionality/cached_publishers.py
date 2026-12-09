"""Publish data already acquired by the shared high-level API client."""
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import Image, CameraInfo
from tf2_ros import TransformBroadcaster

from .telemetry_node import publish_kinematics
from .get_image_from_sim_node import publish_image


class CachedKinematicsNode(Node):
    def __init__(self, client):
        super().__init__("kinematics_from_sim")
        self.client = client
        self.last_data = None
        self.declare_parameter("frame_id", "odom")
        self.declare_parameter("child_frame_id", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("pose_topic", "/drone_state/pose")
        self.declare_parameter("velocity_topic", "/drone_state/velocity")
        self.declare_parameter("rate_hz", 10.0)
        rate = float(self.get_parameter("rate_hz").value)
        if rate <= 0:
            raise ValueError("kinematics rate_hz must be positive")
        self.broadcaster = TransformBroadcaster(self) if self.get_parameter("publish_tf").value else None
        self.pose_pub = self.create_publisher(PoseStamped, self.get_parameter("pose_topic").value, 10)
        self.velocity_pub = self.create_publisher(TwistStamped, self.get_parameter("velocity_topic").value, 10)
        self.create_timer(1.0 / rate, self.poll)

    def poll(self):
        data = self.client.get_sim_kinematics()
        if data is None or data is self.last_data:
            return
        try:
            publish_kinematics(self, data)
            self.last_data = data
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f"Invalid cached kinematics: {exc}")


class CachedCameraNode(Node):
    def __init__(self, client):
        super().__init__("image_from_sim")
        self.client = client
        self.last_image = None
        self.declare_parameter("frame_id", "camera")
        self.declare_parameter("camera_id", 0)
        self.declare_parameter("camera_matrix", [0.0] * 9)
        self.declare_parameter("distortion_coefficients", [0.0] * 5)
        self.declare_parameter("image_topic", "/drone_vision/image_from_sim")
        self.declare_parameter("camera_info_topic", "/drone_vision/camera_info")
        self.declare_parameter("rate_hz", getattr(client, "_ros_camera_rate_hz", 1.0))
        rate = float(self.get_parameter("rate_hz").value)
        if rate <= 0:
            raise ValueError("camera rate_hz must be positive")
        self.frame_id = self.get_parameter("frame_id").value
        self.client.set_camera_id(int(self.get_parameter("camera_id").value))
        self.image_pub = self.create_publisher(Image, self.get_parameter("image_topic").value, 10)
        self.info_pub = self.create_publisher(CameraInfo, self.get_parameter("camera_info_topic").value, 10)
        self.create_timer(1.0 / rate, self.poll)

    def poll(self):
        image = self.client.getImage()
        if image is None or image is self.last_image:
            return
        try:
            publish_image(self, image)
            self.last_image = image
        except (ValueError, TypeError) as exc:
            self.get_logger().warning(f"Invalid cached image: {exc}")
