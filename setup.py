from glob import glob
import os
from setuptools import find_packages, setup

package_name = "computer_vision_functionality"

setup(
    name=package_name,
    version="1.2.0",
    packages=find_packages(exclude=["test", "tests", "computer_vision_functionality.agrotechsimapi*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
    ],
    install_requires=[
        "setuptools", "agrotechsimapi==1.2.0", "inavmspapi==1.1.0",
        "opencv-python==4.13.0.92", "opencv-contrib-python==4.13.0.92",
    ],
    zip_safe=False,
    maintainer="AgroTechAvia",
    maintainer_email="example@main.com",
    description="ROS 2 sensor and telemetry bridge for AgroTechSim",
    license="TODO: License declaration",
    entry_points={"console_scripts": [
        "get_image_from_sim_node = computer_vision_functionality.get_image_from_sim_node:main",
        "recognition_of_aruco_marker_node = computer_vision_functionality.recognition_of_aruco_marker_node:main",
        "read_lidar_point_cloud_node = computer_vision_functionality.get_point_cloud_by_lidar_from_sim_node:main",
        "laser_scan_node = computer_vision_functionality.scan_node:main",
        "kinematics_node = computer_vision_functionality.telemetry_node:main",
        "teleop_control_node = computer_vision_functionality.teleop_node:main",
        "keyboard_teleop_node = computer_vision_functionality.keyboard_teleop:main",
        "range_node = computer_vision_functionality.range_node:main",
        "gps_node = computer_vision_functionality.gps_node:main",
        "msp_telemetry_node = computer_vision_functionality.msp_telemetry_node:main",
    ]},
)