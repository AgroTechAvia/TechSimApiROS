from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ip_address", default_value="127.0.0.1"),
        DeclareLaunchArgument("port", default_value="8080"),
        DeclareLaunchArgument("color", default_value="false"),
        Node(package="computer_vision_functionality", executable="read_lidar_point_cloud_node",
             output="screen", parameters=[{
                 "host_ip": LaunchConfiguration("ip_address"),
                 "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
                 "rate_hz": 5.0, "is_get_color": ParameterValue(LaunchConfiguration("color"), value_type=bool),
             }]),
    ])