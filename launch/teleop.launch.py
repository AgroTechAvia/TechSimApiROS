"""Launch explicit, separate flight control for the simulator."""
import time
import rclpy

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from computer_vision_functionality.visualization_discovery import validate_shared_client


def start_shared(context):
    rclpy.init(args=[])
    probe = rclpy.create_node("teleop_client_discovery")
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
            }, require_camera=LaunchConfiguration("publish_camera").perform(context).lower() in ("true", "1"),
               require_kinematics=LaunchConfiguration("publish_kinematics").perform(context).lower() in ("true", "1"))
            return [LogInfo(msg="Reusing existing teleop_control API client and its settings")]
        if ("kinematics_from_sim" in nodes or "image_from_sim" in nodes
                or probe.get_publishers_info_by_topic("/drone_state/pose")
                or probe.get_publishers_info_by_topic("/drone_vision/image_from_sim")):
            raise RuntimeError("Legacy sensor nodes already run without the shared API client; stop them before launch")
    finally:
        probe.destroy_node()
        rclpy.shutdown()
    control = Node(package="computer_vision_functionality", executable="teleop_control_node",
                 output="screen", parameters=[LaunchConfiguration("parameters_file"), {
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
                     "publish_camera": ParameterValue(LaunchConfiguration("publish_camera"), value_type=bool),
                     "publish_kinematics": ParameterValue(LaunchConfiguration("publish_kinematics"), value_type=bool),
                     "camera_rate_hz": 1.0,
                 }])
    return [RegisterEventHandler(OnProcessExit(
                target_action=control, on_exit=[EmitEvent(event=Shutdown(reason="shared API client exited"))])),
            control]



def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ip_address", default_value="127.0.0.1"),
        DeclareLaunchArgument("parameters_file", default_value=PathJoinSubstitution([
            FindPackageShare("computer_vision_functionality"), "config", "visualization.yaml"])),
        DeclareLaunchArgument("port", default_value="8080"),
        DeclareLaunchArgument("msp_port", default_value="5762"),
        DeclareLaunchArgument("step_size", default_value="0.25"),
        DeclareLaunchArgument("max_speed", default_value="0.5"),
        DeclareLaunchArgument("height_step", default_value="0.25"),
        DeclareLaunchArgument("yaw_step_degrees", default_value="10.0"),
        DeclareLaunchArgument("min_height", default_value="0.3"),
        DeclareLaunchArgument("max_height", default_value="20.0"),
        DeclareLaunchArgument("drone_name", default_value="EDU_EXTENDED"),
        DeclareLaunchArgument("calibration", default_value="edu-ext"),
        DeclareLaunchArgument("drone_preset", default_value=LaunchConfiguration("calibration"),
                              description="PID calibration: edu-ext, edu-constructor, edu, or a saved custom profile"),
        DeclareLaunchArgument("publish_camera", default_value="true"),
        DeclareLaunchArgument("publish_kinematics", default_value="true"),
        OpaqueFunction(function=start_shared),
    ])
