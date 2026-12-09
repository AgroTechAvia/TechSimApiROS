"""Launch sensors and RViz with configurable camera mounting."""
import os
import time

import rclpy

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from computer_vision_functionality.visualization_discovery import validate_shared_client



def start_shared_client(context):
    rclpy.init(args=[])
    probe = rclpy.create_node("visualization_client_discovery")
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.1)
        node_names = [name for name, namespace in probe.get_node_names_and_namespaces()]
        if node_names.count("teleop_control") > 1:
            raise RuntimeError("Multiple teleop_control nodes found; stop duplicates before launch")
        nodes = set(node_names)
        if "teleop_control" in nodes:
            validate_shared_client(probe, {
                "host_ip": LaunchConfiguration("ip_address").perform(context),
                "port": int(LaunchConfiguration("port").perform(context)),
                "msp_port": int(LaunchConfiguration("msp_port").perform(context)),
                "drone_name": LaunchConfiguration("drone_name").perform(context),
                "calibration": LaunchConfiguration("drone_preset").perform(context),
                "camera_id": int(LaunchConfiguration("camera_id").perform(context)),
                "capture_type": LaunchConfiguration("capture_type").perform(context),
                "camera_rate_hz": float(LaunchConfiguration("camera_rate_hz").perform(context)),
                "step_size": float(LaunchConfiguration("step_size").perform(context)),
                "height_step": float(LaunchConfiguration("height_step").perform(context)),
                "yaw_step_degrees": float(LaunchConfiguration("yaw_step_degrees").perform(context)),
                "max_speed": float(LaunchConfiguration("max_speed").perform(context)),
                "min_height": float(LaunchConfiguration("min_height").perform(context)),
                "max_height": float(LaunchConfiguration("max_height").perform(context)),
            }, require_camera=LaunchConfiguration("camera").perform(context).lower() in ("true", "1"))
            return [LogInfo(msg="Reusing existing teleop_control API client and its settings")]
        if ("kinematics_from_sim" in nodes or "image_from_sim" in nodes
                or probe.get_publishers_info_by_topic("/drone_state/pose")
                or probe.get_publishers_info_by_topic("/drone_vision/image_from_sim")):
            raise RuntimeError("Legacy sensor nodes already run without the shared API client; stop them before launch")
    finally:
        probe.destroy_node()
        rclpy.shutdown()
    package = "computer_vision_functionality"
    control = Node(package=package, executable="teleop_control_node", output="screen",
                 parameters=[LaunchConfiguration("parameters_file"), {
                     "host_ip": LaunchConfiguration("ip_address"),
                     "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
                     "msp_port": ParameterValue(LaunchConfiguration("msp_port"), value_type=int),
                     "drone_name": LaunchConfiguration("drone_name"),
                     "calibration": LaunchConfiguration("drone_preset"),
                     "publish_camera": ParameterValue(LaunchConfiguration("camera"), value_type=bool),
                     "camera_rate_hz": ParameterValue(LaunchConfiguration("camera_rate_hz"), value_type=float),
                     "camera_id": ParameterValue(LaunchConfiguration("camera_id"), value_type=int),
                     "capture_type": LaunchConfiguration("capture_type"),
                     "step_size": ParameterValue(LaunchConfiguration("step_size"), value_type=float),
                     "height_step": ParameterValue(LaunchConfiguration("height_step"), value_type=float),
                     "yaw_step_degrees": ParameterValue(LaunchConfiguration("yaw_step_degrees"), value_type=float),
                     "max_speed": ParameterValue(LaunchConfiguration("max_speed"), value_type=float),
                     "min_height": ParameterValue(LaunchConfiguration("min_height"), value_type=float),
                     "max_height": ParameterValue(LaunchConfiguration("max_height"), value_type=float),
                 }])
    return [RegisterEventHandler(OnProcessExit(
                target_action=control, on_exit=[EmitEvent(event=Shutdown(reason="shared API client exited"))])),
            control]


def start_visual_aux(context):
    rclpy.init(args=[])
    probe = rclpy.create_node("visualization_sensor_discovery")
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.1)
        nodes = {name for name, namespace in probe.get_node_names_and_namespaces()}
        have_lidar = bool(probe.get_publishers_info_by_topic("/drone_sensors/point_cloud"))
        have_aruco = bool(probe.get_publishers_info_by_topic("/drone_vision/image_with_marks"))
    finally:
        probe.destroy_node()
        rclpy.shutdown()
    package = "computer_vision_functionality"
    share = FindPackageShare(package)
    common = {"host_ip": LaunchConfiguration("ip_address"),
              "port": ParameterValue(LaunchConfiguration("port"), value_type=int)}
    actions = []
    if not have_lidar:
        actions.append(Node(package=package, executable="read_lidar_point_cloud_node", output="screen",
            condition=IfCondition(LaunchConfiguration("lidar3d")),
            parameters=[common, {"publish_sensor_tf": True, "rate_hz": ParameterValue(LaunchConfiguration("lidar_rate_hz"), value_type=float),
                "channel_count": ParameterValue(LaunchConfiguration("lidar_channels"), value_type=int),
                "points_per_channel": ParameterValue(LaunchConfiguration("lidar_points"), value_type=int),
                "is_get_color": ParameterValue(LaunchConfiguration("lidar_color"), value_type=bool)}]))
    if not have_aruco:
        actions.append(Node(package=package, executable="recognition_of_aruco_marker_node", output="screen",
            condition=IfCondition(LaunchConfiguration("aruco")),
            parameters=[LaunchConfiguration("parameters_file"), {
                "marker_size": ParameterValue(LaunchConfiguration("marker_size"), value_type=float)}]))
    if "camera_mount_tf" not in nodes:
        actions.append(Node(package="tf2_ros", executable="static_transform_publisher", name="camera_mount_tf",
            condition=IfCondition(LaunchConfiguration("camera_tf")),
            arguments=["--x", LaunchConfiguration("camera_x"), "--y", LaunchConfiguration("camera_y"),
                       "--z", LaunchConfiguration("camera_z"), "--qx", LaunchConfiguration("camera_qx"),
                       "--qy", LaunchConfiguration("camera_qy"), "--qz", LaunchConfiguration("camera_qz"),
                       "--qw", LaunchConfiguration("camera_qw"), "--frame-id", "base_link",
                       "--child-frame-id", "camera_optical_frame"]))
    if "rviz2" not in nodes:
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
            condition=IfCondition(LaunchConfiguration("rviz")),
            additional_env={"QT_QPA_PLATFORM": "xcb"} if "WSL_DISTRO_NAME" in os.environ else {},
            arguments=["-d", PathJoinSubstitution([share, "config", "visualization.rviz"])]))
    return actions

def generate_launch_description():
    package = "computer_vision_functionality"
    share = FindPackageShare(package)
    common = {"host_ip": LaunchConfiguration("ip_address"),
              "port": ParameterValue(LaunchConfiguration("port"), value_type=int)}
    config = LaunchConfiguration("parameters_file")
    return LaunchDescription([
        DeclareLaunchArgument("ip_address", default_value="127.0.0.1"),
        DeclareLaunchArgument("port", default_value="8080"),
        DeclareLaunchArgument("msp_port", default_value="5762"),
        DeclareLaunchArgument("drone_name", default_value="EDU_EXTENDED"),
        DeclareLaunchArgument("drone_preset", default_value="edu-ext",
                              description="API calibration: edu-ext, edu-constructor, edu, or saved profile"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("camera_id", default_value="0"),
        DeclareLaunchArgument("camera_rate_hz", default_value="1.0"),
        DeclareLaunchArgument("capture_type", default_value="color"),
        DeclareLaunchArgument("lidar_channels", default_value="16"),
        DeclareLaunchArgument("lidar_points", default_value="512"),
        DeclareLaunchArgument("lidar_rate_hz", default_value="5.0"),
        DeclareLaunchArgument("step_size", default_value="0.25"),
        DeclareLaunchArgument("height_step", default_value="0.25"),
        DeclareLaunchArgument("yaw_step_degrees", default_value="10.0"),
        DeclareLaunchArgument("max_speed", default_value="0.5"),
        DeclareLaunchArgument("min_height", default_value="0.3"),
        DeclareLaunchArgument("max_height", default_value="20.0"),
        DeclareLaunchArgument("aruco", default_value="true"),
        DeclareLaunchArgument("marker_size", default_value="0.4",
                              description="ArUco black-square side length in metres"),
        DeclareLaunchArgument("lidar3d", default_value="true"),
        DeclareLaunchArgument("lidar_color", default_value="true"),
        DeclareLaunchArgument("camera_tf", default_value="true",
                              description="Publish a user-configured camera mounting transform"),
        DeclareLaunchArgument("camera_x", default_value="0.0"),
        DeclareLaunchArgument("camera_y", default_value="0.0"),
        DeclareLaunchArgument("camera_z", default_value="0.0"),
        DeclareLaunchArgument("camera_qx", default_value="-0.5"),
        DeclareLaunchArgument("camera_qy", default_value="0.5"),
        DeclareLaunchArgument("camera_qz", default_value="-0.5"),
        DeclareLaunchArgument("camera_qw", default_value="0.5"),
        DeclareLaunchArgument("parameters_file",
                              default_value=PathJoinSubstitution([share, "config", "visualization.yaml"])),
        OpaqueFunction(function=start_shared_client),
        OpaqueFunction(function=start_visual_aux),
    ])
