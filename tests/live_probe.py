"""Read-only live check of ROS topics from a running AgroTechSim instance."""
import argparse
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan, PointCloud2, Range, NavSatFix
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32, Int32MultiArray

from computer_vision_functionality.get_image_from_sim_node import ImageFromSimNode
from computer_vision_functionality.get_point_cloud_by_lidar_from_sim_node import LidarReaderNode
from computer_vision_functionality.scan_node import LaserScanNode
from computer_vision_functionality.telemetry_node import KinematicsNode
from computer_vision_functionality.range_node import RangeNode
from computer_vision_functionality.gps_node import GpsNode
from computer_vision_functionality.msp_telemetry_node import MspTelemetryNode


def collect(nodes, topics, seconds=12):
    executor = SingleThreadedExecutor()
    subscriber = Node("live_telemetry_checker")
    received = {}
    subscriptions = []
    try:
        for topic, typ in topics:
            qos = 10 if typ in (Image, PoseStamped) else qos_profile_sensor_data
            subscriptions.append(subscriber.create_subscription(
                typ, topic, lambda msg, topic=topic: received.__setitem__(topic, msg), qos))
        for node in nodes + [subscriber]:
            executor.add_node(node)
        deadline = time.monotonic() + seconds
        while len(received) < len(topics) and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        for topic, _ in topics:
            msg = received.get(topic)
            if msg is None:
                print(f"{topic}: NO DATA", flush=True)
            elif isinstance(msg, Image):
                print(f"{topic}: {msg.width}x{msg.height} {msg.encoding}", flush=True)
            elif isinstance(msg, PointCloud2):
                print(f"{topic}: {msg.width}x{msg.height} frame={msg.header.frame_id} fields={[f.name for f in msg.fields]}", flush=True)
            elif isinstance(msg, LaserScan):
                print(f"{topic}: {len(msg.ranges)} ranges", flush=True)
            elif isinstance(msg, NavSatFix):
                print(f"{topic}: status={msg.status.status}, lat={msg.latitude}, lon={msg.longitude}", flush=True)
            elif isinstance(msg, PoseStamped):
                print(f"{topic}: pose received in {msg.header.frame_id}", flush=True)
            elif isinstance(msg, Int32MultiArray):
                print(f"{topic}: {len(msg.data)} raw values", flush=True)
            else:
                print(f"{topic}: {getattr(msg, 'range', getattr(msg, 'data', 'received'))}", flush=True)
        return len(received) == len(topics)
    finally:
        executor.shutdown()
        for node in nodes + [subscriber]:
            node.destroy_node()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", required=True)
    parser.add_argument("--rpc-port", type=int, default=8080)
    parser.add_argument("--msp-port", type=int, default=5762)
    parser.add_argument("--color", action="store_true")
    args = parser.parse_args()
    rclpy.init(args=["--ros-args", "-p", f"host_ip:={args.host}",
                     "-p", f"port:={args.rpc_port}", "-p", f"msp_port:={args.msp_port}",
                     "-p", "rate_hz:=1.0", "-p", "channel_count:=4",
                     "-p", "points_per_channel:=64",
                     "-p", f"is_get_color:={str(args.color).lower()}"])
    try:
        rpc_ok = collect([ImageFromSimNode(), LidarReaderNode(), LaserScanNode(),
                          KinematicsNode(), RangeNode()],
                         [("/drone_vision/image_from_sim", Image),
                          ("/drone_sensors/point_cloud", PointCloud2),
                          ("/drone_sensors/scan", LaserScan),
                          ("/drone_state/pose", PoseStamped),
                          ("/drone_sensors/range", Range)])
        gps_ok = collect([GpsNode()], [("/drone_sensors/gps", NavSatFix)])
        msp_ok = collect([MspTelemetryNode()],
                         [("/drone_sensors/imu_raw", Int32MultiArray),
                          ("/drone_state/barometric_altitude", Float32),
                          ("/drone_state/battery_voltage", Float32),
                          ("/drone_state/battery_current", Float32),
                          ("/drone_state/battery_consumed_mah", Float32)])
        print(f"RESULT rpc={rpc_ok} gps={gps_ok} msp={msp_ok}", flush=True)
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()