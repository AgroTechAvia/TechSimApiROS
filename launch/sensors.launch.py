"""Start independently configurable simulator sensor nodes."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    common = {"host_ip": LaunchConfiguration("ip_address"),
              "port": ParameterValue(LaunchConfiguration("port"), value_type=int)}
    package = "computer_vision_functionality"
    return LaunchDescription([
        DeclareLaunchArgument("ip_address", default_value="127.0.0.1"),
        DeclareLaunchArgument("port", default_value="8080"),
        DeclareLaunchArgument("msp_port", default_value="5762"),
        DeclareLaunchArgument("drone_name", default_value="EDU_EXTENDED"),
        DeclareLaunchArgument("drone_preset", default_value="edu-ext"),
        DeclareLaunchArgument("parameters_file", default_value=PathJoinSubstitution([
            FindPackageShare(package), "config", "visualization.yaml"])),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("lidar3d", default_value="true"),
        DeclareLaunchArgument("scan", default_value="false"),
        DeclareLaunchArgument("kinematics", default_value="true"),
        DeclareLaunchArgument("rangefinder", default_value="false"),
        DeclareLaunchArgument("radar", default_value="false"),
        DeclareLaunchArgument("gps", default_value="false"),
        DeclareLaunchArgument("msp_telemetry", default_value="false"),
        DeclareLaunchArgument("aruco", default_value="false"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare(package), "launch", "teleop.launch.py"])),
            launch_arguments={
                "ip_address": LaunchConfiguration("ip_address"),
                "port": LaunchConfiguration("port"),
                "msp_port": LaunchConfiguration("msp_port"),
                "drone_name": LaunchConfiguration("drone_name"),
                "drone_preset": LaunchConfiguration("drone_preset"),
                "publish_camera": LaunchConfiguration("camera"),
                "publish_kinematics": LaunchConfiguration("kinematics"),
                "parameters_file": LaunchConfiguration("parameters_file"),
            }.items(),
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration("camera"), "'.lower() in ('true','1') or '",
                LaunchConfiguration("kinematics"), "'.lower() in ('true','1')"]))),
        Node(package=package, executable="read_lidar_point_cloud_node", output="screen",
             parameters=[common, {"rate_hz": 5.0}], condition=IfCondition(LaunchConfiguration("lidar3d"))),
        Node(package=package, executable="laser_scan_node", output="screen",
             parameters=[common], condition=IfCondition(LaunchConfiguration("scan"))),
        Node(package=package, executable="range_node", name="rangefinder_from_sim", output="screen",
             parameters=[common, {"sensor_type": "rangefinder", "topic": "/drone_sensors/range"}],
             condition=IfCondition(LaunchConfiguration("rangefinder"))),
        Node(package=package, executable="range_node", name="radar_from_sim", output="screen",
             parameters=[common, {"sensor_type": "radar", "topic": "/drone_sensors/radar"}],
             condition=IfCondition(LaunchConfiguration("radar"))),
        Node(package=package, executable="gps_node", output="screen",
             parameters=[{"host_ip": LaunchConfiguration("ip_address"),
                          "msp_port": ParameterValue(LaunchConfiguration("msp_port"), value_type=int)}],
             condition=IfCondition(LaunchConfiguration("gps"))),
        Node(package=package, executable="msp_telemetry_node", output="screen",
             parameters=[{"host_ip": LaunchConfiguration("ip_address"),
                          "msp_port": ParameterValue(LaunchConfiguration("msp_port"), value_type=int)}],
             condition=IfCondition(LaunchConfiguration("msp_telemetry"))),
        Node(package=package, executable="recognition_of_aruco_marker_node", output="screen",
             parameters=[LaunchConfiguration("parameters_file")],
             condition=IfCondition(LaunchConfiguration("aruco"))),
    ])