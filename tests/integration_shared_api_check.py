"""Real TechSimApi control threads and ROS cache publishers with fake transports."""
import threading
import sys
import time
from unittest.mock import patch

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
import agrotechsimapi.high_level_client as api
from computer_vision_functionality.teleop_node import TeleopNode
from computer_vision_functionality.cached_publishers import CachedCameraNode, CachedKinematicsNode


class FakeRpc:
    def close(self): pass


class FakeSim:
    instances = []
    def __init__(self, address, port):
        self.rpc_client = FakeRpc()
        self.kinematics_count = 0
        self.camera_count = 0
        self.range_count = 0
        self.capture_types = []
        FakeSim.instances.append(self)

    def get_kinametics_data(self):
        self.kinematics_count += 1
        return {"location": [1.0, 2.0, 3.0], "orientation": [0.0, 0.0, 0.0, 1.0],
                "linear_velocity": [0.1, 0.2, 0.3], "angular_velocity": [0.0, 0.0, 0.0]}

    def get_camera_capture(self, camera_id=0, type=None):
        self.camera_count += 1
        self.capture_types.append(type)
        return np.full((480, 640, 3), 255, dtype=np.uint8)

    def get_range_data(self, **kwargs):
        self.range_count += 1
        return 1.0


class FakeTransmitter:
    def __init__(self, address): self.is_connect = False
    def connect(self): self.is_connect = True
    def disconnect(self): self.is_connect = False


class FakeControl:
    def __init__(self, transmitter): pass
    def send_RAW_RC(self, data): return True
    def receive_msg(self): return {"code": 200}


def main():
    thermal = "--thermal" in sys.argv
    rclpy.init(args=["--ros-args", "-p", "capture_type:=thermal"] if thermal else [])
    with patch.object(api, "SimClient", FakeSim), \
         patch.object(api, "TCPTransmitter", FakeTransmitter), \
         patch.object(api, "MultirotorControl", FakeControl), \
         patch.object(api.HighLevelSimClient, "add_range_for_althold", return_value=True):
        owner = TeleopNode()
        assert owner.client._image_processing_timer.interval == 1.0
        kin = CachedKinematicsNode(owner.client)
        camera = CachedCameraNode(owner.client)
        subscriber = Node("shared_api_integration_subscriber")
        received = {"pose": 0, "image": 0}
        def on_pose(msg): received["pose"] += 1
        def on_image(msg): received["image"] += 1
        subs = [subscriber.create_subscription(PoseStamped, "/drone_state/pose", on_pose, 10),
                subscriber.create_subscription(Image, "/drone_vision/image_from_sim", on_image, 10)]
        executor = MultiThreadedExecutor(num_threads=4)
        for node in (owner, kin, camera, subscriber): executor.add_node(node)
        worker = threading.Thread(target=executor.spin, daemon=True)
        worker.start()
        try:
            time.sleep(4.5)
            assert len(FakeSim.instances) == 3, len(FakeSim.instances)
            regular, kinematics, sensors = FakeSim.instances
            assert regular.kinematics_count == 0 and regular.camera_count == 0
            assert kinematics.kinematics_count >= 20 and kinematics.camera_count == 0
            assert sensors.kinematics_count == 0
            assert 2 <= sensors.camera_count <= 6, sensors.camera_count
            assert sensors.camera_count == sensors.range_count
            if thermal:
                from agrotechsimapi import CaptureType
                assert sensors.capture_types[-1] == CaptureType.thermal, sensors.capture_types
            assert received["pose"] >= 15, received
            assert 2 <= received["image"] <= 5, received
            print(f"PASS: one API kinematics source ({kinematics.kinematics_count} RPC), "
                  f"camera {sensors.camera_count} RPC / 4.5s, ROS messages {received}")
        finally:
            executor.shutdown()
            worker.join(timeout=3)
            for node in (subscriber, camera, kin, owner): node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
