"""ROS image -> ArUco pose -> complete TF chain with synthetic marker."""
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image, CameraInfo
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster
from computer_vision_functionality.image_conversion import array_to_image
from computer_vision_functionality.recognition_of_aruco_marker_node import RecognitionOfArucoMarker


def main():
    rclpy.init(args=["--ros-args", "-p", "marker_size:=0.25"])
    marker_node = RecognitionOfArucoMarker()
    fixture = Node("aruco_tf_fixture")
    image_pub = fixture.create_publisher(Image, "/drone_vision/image_from_sim", 10)
    info_pub = fixture.create_publisher(CameraInfo, "/drone_vision/camera_info", 10)
    buffer = Buffer()
    listener = TransformListener(buffer, fixture, spin_thread=False)
    static = StaticTransformBroadcaster(fixture)
    transforms = []
    for parent, child in (("odom", "base_link"), ("base_link", "camera_optical_frame")):
        transform = TransformStamped()
        transform.header.stamp = fixture.get_clock().now().to_msg()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.rotation.w = 1.0
        transforms.append(transform)
    static.sendTransform(transforms)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    marker = cv2.aruco.generateImageMarker(dictionary, 12, 150)
    image = np.full((480, 640, 3), 255, dtype=np.uint8)
    image[165:315, 245:395, :] = marker[:, :, None]
    executor = SingleThreadedExecutor()
    executor.add_node(fixture)
    executor.add_node(marker_node)
    deadline = time.monotonic() + 8
    try:
        while time.monotonic() < deadline:
            stamp = fixture.get_clock().now().to_msg()
            msg = array_to_image(image, encoding="bgr8")
            msg.header.stamp, msg.header.frame_id = stamp, "camera_optical_frame"
            info = CameraInfo()
            info.header = msg.header
            info.width, info.height = 640, 480
            info.k = [300.0, 0.0, 320.0, 0.0, 300.0, 240.0, 0.0, 0.0, 1.0]
            info.d = [0.1, 0.01, 0.001, 0.002, 0.0]
            info_pub.publish(info)
            image_pub.publish(msg)
            for _ in range(5):
                executor.spin_once(timeout_sec=0.05)
            if buffer.can_transform("odom", "marker_12", Time()):
                transform = buffer.lookup_transform("odom", "marker_12", Time())
                assert transform.transform.translation.z > 0
                print("PASS: synthetic ArUco marker has a complete odom -> camera -> marker TF chain")
                return
        raise AssertionError("Marker TF chain not received")
    finally:
        executor.shutdown()
        marker_node.destroy_node()
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
