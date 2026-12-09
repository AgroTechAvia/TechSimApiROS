"""Publish simulator camera captures and uncalibrated camera information."""
import cv2
from .image_conversion import array_to_image
from sensor_msgs.msg import CameraInfo, Image
from agrotechsimapi import CaptureType

from .common import SimulatorNode, run_node


class ImageFromSimNode(SimulatorNode):
    def __init__(self):
        super().__init__("image_from_sim", default_rate_hz=1.0)
        self.declare_parameter("camera_id", 0)
        self.declare_parameter("capture_type", "color")
        self.declare_parameter("frame_id", "camera")
        self.declare_parameter("camera_matrix", [0.0] * 9)
        self.declare_parameter("distortion_coefficients", [0.0] * 5)
        self.declare_parameter("image_topic", "/drone_vision/image_from_sim")
        self.declare_parameter("camera_info_topic", "/drone_vision/camera_info")
        self.camera_id = int(self.get_parameter("camera_id").value)
        capture_name = self.get_parameter("capture_type").value
        try:
            self.capture_type = CaptureType[capture_name]
        except KeyError as exc:
            raise ValueError(f"Unknown capture_type: {capture_name}") from exc
        self.frame_id = self.get_parameter("frame_id").value
        self.image_pub = self.create_publisher(Image, self.get_parameter("image_topic").value, 10)
        self.info_pub = self.create_publisher(CameraInfo, self.get_parameter("camera_info_topic").value, 10)
        self.create_timer(self.period, self.poll)

    def publish_data(self):
        publish_image(self, self.client.get_camera_capture(camera_id=self.camera_id, type=self.capture_type))


def publish_image(self, image):
    if image is None or image.size == 0:
        return
    if image.ndim == 3 and image.shape[2] == 4:
        image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    if image.ndim == 3 and image.shape[2] == 3:
        encoding = "bgr8"
    elif image.ndim == 2:
        encoding = "mono8"
    else:
        raise ValueError(f"Unsupported image shape: {image.shape}")
    msg = array_to_image(image, encoding=encoding)
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.header.frame_id = self.frame_id
    info = CameraInfo()
    info.header = msg.header
    info.height, info.width = image.shape[:2]
    matrix = list(self.get_parameter("camera_matrix").value)
    if len(matrix) != 9:
        raise ValueError("camera_matrix must contain 9 values")
    if matrix[0] > 0 and matrix[4] > 0:
        info.k = [float(v) for v in matrix]
        info.p = [info.k[0], info.k[1], info.k[2], 0.0,
                  info.k[3], info.k[4], info.k[5], 0.0,
                  info.k[6], info.k[7], info.k[8], 0.0]
        info.d = [float(v) for v in self.get_parameter("distortion_coefficients").value]
        info.distortion_model = "plumb_bob"
    # K[0] == 0 marks the camera as uncalibrated, per ROS CameraInfo.
    self.info_pub.publish(info)
    self.image_pub.publish(msg)


def main(args=None):
    run_node(ImageFromSimNode, args)