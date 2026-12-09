"""Start missing visualization publishers and interactive keyboard flight."""
import os
import time

import rclpy
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, LogInfo, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from computer_vision_functionality.visualization_discovery import (
    REQUIRED_TOPICS, missing_components, validate_shared_client)


def discover_and_launch(context):
    rclpy.init(args=[])
    probe = rclpy.create_node("teleop_visualization_discovery")
    try:
        # DDS discovery is asynchronous; use a bounded discovery interval.
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.1)
        node_names = [name for name, namespace in probe.get_node_names_and_namespaces()]
        if node_names.count("teleop_control") > 1:
            raise RuntimeError("Multiple teleop_control nodes found; stop duplicates before launch")
        nodes = set(node_names)
        if "teleop_control" not in nodes and ("kinematics_from_sim" in nodes or "image_from_sim" in nodes):
            raise RuntimeError("Legacy sensor nodes already run without the shared API client; stop them before launch")
        publishers = {name: bool(probe.get_publishers_info_by_topic(name)) for name in REQUIRED_TOPICS}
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
            }, require_camera=True)
        elif publishers.get("/drone_state/pose") or publishers.get("/drone_vision/image_from_sim"):
            raise RuntimeError("Existing pose or camera publisher is not the shared API client; stop it before launch")
        missing = missing_components(publishers)
    finally:
        probe.destroy_node()
        rclpy.shutdown()

    package = "computer_vision_functionality"
    share = FindPackageShare(package)
    config = LaunchConfiguration("parameters_file")
    common = {"host_ip": LaunchConfiguration("ip_address"),
              "port": ParameterValue(LaunchConfiguration("port"), value_type=int)}
    actions = [LogInfo(msg="Missing visualization components: " + (", ".join(missing) or "none"))]
    if "teleop_control" in nodes:
        actions.append(LogInfo(msg="Reusing existing teleop_control API client and its settings"))
        if "camera" in missing or "kinematics" in missing:
            actions.append(LogInfo(msg="Waiting for cached camera and kinematics publishers from shared client"))
    if "lidar" in missing:
        actions.append(Node(package=package, executable="read_lidar_point_cloud_node", output="screen",
                            parameters=[common, {"publish_sensor_tf": True,
                                "is_get_color": ParameterValue(LaunchConfiguration("lidar_color"), value_type=bool),
                                "rate_hz": ParameterValue(LaunchConfiguration("lidar_rate_hz"), value_type=float),
                                "channel_count": ParameterValue(LaunchConfiguration("lidar_channels"), value_type=int),
                                "points_per_channel": ParameterValue(LaunchConfiguration("lidar_points"), value_type=int)}]))
    if "aruco" in missing:
        actions.append(Node(package=package, executable="recognition_of_aruco_marker_node",
                            output="screen", condition=IfCondition(LaunchConfiguration("aruco")), parameters=[config, {
                                "marker_size": ParameterValue(LaunchConfiguration("marker_size"), value_type=float)}]))
    if "camera_mount_tf" not in nodes:
        actions.append(Node(package="tf2_ros", executable="static_transform_publisher",
                            name="camera_mount_tf", condition=IfCondition(LaunchConfiguration("camera_tf")),
                            arguments=["--x", LaunchConfiguration("camera_x"), "--y", LaunchConfiguration("camera_y"),
                                       "--z", LaunchConfiguration("camera_z"),
                                       "--qx", LaunchConfiguration("camera_qx"), "--qy", LaunchConfiguration("camera_qy"),
                                       "--qz", LaunchConfiguration("camera_qz"), "--qw", LaunchConfiguration("camera_qw"),
                                       "--frame-id", "base_link", "--child-frame-id", "camera_optical_frame"]))
    if missing and "rviz2" not in nodes:
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
                            condition=IfCondition(LaunchConfiguration("rviz")),
                            additional_env={"QT_QPA_PLATFORM": "xcb"} if "WSL_DISTRO_NAME" in os.environ else {},
                            arguments=["-d", PathJoinSubstitution([share, "config", "visualization.rviz"])]))
    control = None
    if "teleop_control" not in nodes:
        control = Node(package=package, executable="teleop_control_node", output="screen", parameters=[config, {
        "host_ip": LaunchConfiguration("ip_address"),
        "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
        "msp_port": ParameterValue(LaunchConfiguration("msp_port"), value_type=int),
        "step_size": ParameterValue(LaunchConfiguration("step_size"), value_type=float),
        "max_speed": ParameterValue(LaunchConfiguration("max_speed"), value_type=float),
        "height_step": ParameterValue(LaunchConfiguration("height_step"), value_type=float),
        "yaw_step_degrees": ParameterValue(LaunchConfiguration("yaw_step_degrees"), value_type=float),
        "min_height": ParameterValue(LaunchConfiguration("min_height"), value_type=float),
        "max_height": ParameterValue(LaunchConfiguration("max_height"), value_type=float),
        "drone_name": LaunchConfiguration("drone_name"),
        "calibration": LaunchConfiguration("drone_preset"),
        "publish_camera": True,
        "camera_rate_hz": ParameterValue(LaunchConfiguration("camera_rate_hz"), value_type=float),
        "camera_id": ParameterValue(LaunchConfiguration("camera_id"), value_type=int),
        "capture_type": LaunchConfiguration("capture_type"),
    }])
    keyboard = Node(package=package, executable="keyboard_teleop_node", output="screen")
    for action in ([control, keyboard] if control is not None else [keyboard]):
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=action, on_exit=[EmitEvent(event=Shutdown(reason="teleop process exited"))])))
    if control is not None:
        actions.append(control)
    actions.append(keyboard)
    return actions


def generate_launch_description():
    share = FindPackageShare("computer_vision_functionality")
    defaults = [
        ("ip_address", "127.0.0.1"), ("port", "8080"), ("msp_port", "5762"),
        ("step_size", "0.25"), ("max_speed", "0.5"), ("height_step", "0.25"),
        ("marker_size", "0.4"), ("aruco", "true"),
        ("lidar_channels", "16"), ("lidar_points", "512"),
        ("lidar_rate_hz", "5.0"), ("lidar_color", "true"),
        ("camera_id", "0"), ("camera_rate_hz", "1.0"), ("capture_type", "color"),
        ("yaw_step_degrees", "10.0"), ("min_height", "0.3"), ("max_height", "20.0"),
        ("drone_name", "EDU_EXTENDED"), ("calibration", "edu-ext"), ("rviz", "true"),
        ("camera_tf", "true"), ("camera_x", "0.0"), ("camera_y", "0.0"), ("camera_z", "0.0"),
        ("camera_qx", "-0.5"), ("camera_qy", "0.5"), ("camera_qz", "-0.5"), ("camera_qw", "0.5"),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value) for name, value in defaults]
        + [DeclareLaunchArgument("drone_preset", default_value=LaunchConfiguration("calibration"),
                                 description="PID calibration: edu-ext, edu-constructor, edu, or a saved custom profile"),
           DeclareLaunchArgument("parameters_file",
             default_value=PathJoinSubstitution([share, "config", "visualization.yaml"])),
           OpaqueFunction(function=discover_and_launch)])
