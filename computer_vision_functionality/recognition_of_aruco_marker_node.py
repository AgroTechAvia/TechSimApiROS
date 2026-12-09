"""Recognize ArUco markers; estimate poses only with camera calibration."""
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from .image_conversion import array_to_image, image_to_bgr
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image, CameraInfo
from tf2_ros import TransformBroadcaster


def rotation_vector_to_quaternion(rvec):
    angle = float(np.linalg.norm(rvec))
    if angle < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    axis = np.asarray(rvec, dtype=float).reshape(3) / angle
    xyz = axis * math.sin(angle / 2.0)
    return (float(xyz[0]), float(xyz[1]), float(xyz[2]), math.cos(angle / 2.0))


class RecognitionOfArucoMarker(Node):
    def __init__(self):
        super().__init__("recognition_of_aruco_marker")
        self.declare_parameter("marker_size", 0.05)
        self.declare_parameter("dictionary", "DICT_ARUCO_ORIGINAL")
        self.declare_parameter("image_topic", "/drone_vision/image_from_sim")
        self.declare_parameter("camera_info_topic", "/drone_vision/camera_info")
        self.declare_parameter("output_topic", "/drone_vision/image_with_marks")
        self.declare_parameter("marker_topic", "/drone_vision/markers_tf")
        self.declare_parameter("publish_tf", True)
        self.marker_size = float(self.get_parameter("marker_size").value)
        if self.marker_size <= 0:
            raise ValueError("marker_size must be positive")
        dictionary_name = self.get_parameter("dictionary").value
        dictionary_id = getattr(cv2.aruco, dictionary_name, None)
        if dictionary_id is None:
            raise ValueError(f"Unknown ArUco dictionary: {dictionary_name}")
        dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        self.detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        self.camera_info = None
        self.warned_uncalibrated = False
        self.image_pub = self.create_publisher(Image, self.get_parameter("output_topic").value, 10)
        self.marker_pub = self.create_publisher(TransformStamped, self.get_parameter("marker_topic").value, 10)
        self.broadcaster = TransformBroadcaster(self) if self.get_parameter("publish_tf").value else None
        self.create_subscription(Image, self.get_parameter("image_topic").value, self.on_image, 10)
        self.create_subscription(CameraInfo, self.get_parameter("camera_info_topic").value, self.on_info, 10)

    def on_info(self, msg):
        self.camera_info = msg

    def on_image(self, image_msg):
        image = image_to_bgr(image_msg)
        corners, ids, _ = self.detector.detectMarkers(image)
        annotated = image.copy()
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(annotated, corners, ids)
            info = self.camera_info
            calibrated = (info is not None and info.k[0] > 0 and
                          info.width == image_msg.width and info.height == image_msg.height and
                          info.header.frame_id == image_msg.header.frame_id)
            if calibrated:
                self.publish_poses(corners, ids, info, image_msg.header)
            elif not self.warned_uncalibrated:
                self.get_logger().warning("Camera is uncalibrated; marker poses are disabled")
                self.warned_uncalibrated = True
        output = array_to_image(annotated, encoding="bgr8")
        output.header = image_msg.header
        self.image_pub.publish(output)

    def publish_poses(self, corners, ids, info, header):
        half = self.marker_size / 2.0
        points = np.array([[-half, half, 0], [half, half, 0],
                           [half, -half, 0], [-half, -half, 0]], dtype=np.float64)
        camera = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        distortion = np.asarray(info.d, dtype=np.float64)
        for corner, marker_id in zip(corners, ids):
            ok, rvec, tvec = cv2.solvePnP(
                points, np.asarray(corner, dtype=np.float64).reshape(4, 2),
                camera, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            transform = TransformStamped()
            transform.header = header
            transform.child_frame_id = f"marker_{int(np.asarray(marker_id).reshape(-1)[0])}"
            (transform.transform.translation.x, transform.transform.translation.y,
             transform.transform.translation.z) = [float(v) for v in tvec.reshape(3)]
            (transform.transform.rotation.x, transform.transform.rotation.y,
             transform.transform.rotation.z, transform.transform.rotation.w) = rotation_vector_to_quaternion(rvec)
            self.marker_pub.publish(transform)
            if self.broadcaster is not None:
                self.broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RecognitionOfArucoMarker()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()