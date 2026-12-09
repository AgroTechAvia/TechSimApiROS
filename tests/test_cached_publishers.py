"""Cached ROS publishers consume the shared client without any RPC."""
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
from builtin_interfaces.msg import Time
from computer_vision_functionality.cached_publishers import CachedCameraNode, CachedKinematicsNode


def test_kinematics_only_publishes_new_cached_samples():
    data = {"location": [1.0, 2.0, 3.0], "orientation": [0.0, 0.0, 0.0, 1.0],
            "linear_velocity": [0.1, 0.2, 0.3], "angular_velocity": [0.0, 0.0, 0.0]}
    node = object.__new__(CachedKinematicsNode)
    node.client = SimpleNamespace(get_sim_kinematics=Mock(return_value=data))
    node.last_data = None
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=1)))
    node.get_parameter = lambda name: SimpleNamespace(value={"frame_id": "odom", "child_frame_id": "base_link"}[name])
    node.pose_pub = SimpleNamespace(publish=Mock())
    node.velocity_pub = SimpleNamespace(publish=Mock())
    node.broadcaster = SimpleNamespace(sendTransform=Mock())
    node.poll()
    node.poll()
    assert node.client.get_sim_kinematics.call_count == 2
    assert node.pose_pub.publish.call_count == 1
    assert node.velocity_pub.publish.call_count == 1
    assert node.broadcaster.sendTransform.call_count == 1
    node.client.get_sim_kinematics.return_value = dict(data)
    node.poll()
    assert node.pose_pub.publish.call_count == 2


def test_camera_only_publishes_new_cached_images():
    image = np.zeros((2, 3, 3), dtype=np.uint8)
    node = object.__new__(CachedCameraNode)
    node.client = SimpleNamespace(getImage=Mock(return_value=image))
    node.last_image = None
    node.frame_id = "camera_optical_frame"
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=1)))
    params = {"camera_matrix": [0.0] * 9, "distortion_coefficients": [0.0] * 5}
    node.get_parameter = lambda name: SimpleNamespace(value=params[name])
    node.image_pub = SimpleNamespace(publish=Mock())
    node.info_pub = SimpleNamespace(publish=Mock())
    node.poll()
    node.poll()
    assert node.client.getImage.call_count == 2
    assert node.image_pub.publish.call_count == 1
    assert node.info_pub.publish.call_count == 1
    node.client.getImage.return_value = image.copy()
    node.poll()
    assert node.image_pub.publish.call_count == 2
