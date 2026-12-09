import time
import rclpy

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def ensure_standalone(context):
    rclpy.init(args=[])
    probe = rclpy.create_node("standalone_vision_discovery")
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.1)
        nodes = {name for name, namespace in probe.get_node_names_and_namespaces()}
        if ("teleop_control" in nodes or
                probe.get_publishers_info_by_topic("/drone_vision/image_from_sim")):
            raise RuntimeError("The shared client or a camera publisher already exists. "
                               "Stop it before using the standalone camera launch.")
        return []
    finally:
        probe.destroy_node()
        rclpy.shutdown()


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ip_address", default_value="127.0.0.1"),
        DeclareLaunchArgument("port", default_value="8080"),
        DeclareLaunchArgument("camera_id", default_value="0"),
        DeclareLaunchArgument("capture_type", default_value="color"),
        OpaqueFunction(function=ensure_standalone),
        Node(package="computer_vision_functionality", executable="get_image_from_sim_node",
             output="screen", parameters=[{
                 "rate_hz": 1.0,
                 "host_ip": LaunchConfiguration("ip_address"),
                 "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
                 "camera_id": ParameterValue(LaunchConfiguration("camera_id"), value_type=int),
                 "capture_type": LaunchConfiguration("capture_type"),
             }]),
        Node(package="computer_vision_functionality", executable="recognition_of_aruco_marker_node",
             output="screen"),
    ])