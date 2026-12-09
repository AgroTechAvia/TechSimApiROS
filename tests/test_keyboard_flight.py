"""Keyboard mapping and visualization discovery planning."""
import pytest
from computer_vision_functionality.keyboard_teleop import key_to_twist
from computer_vision_functionality.visualization_discovery import REQUIRED_TOPICS, missing_components


@pytest.mark.parametrize("key,linear,angular", [
    ("w", (1, 0, 0), 0), ("s", (-1, 0, 0), 0),
    ("a", (0, 1, 0), 0), ("d", (0, -1, 0), 0),
    ("q", (0, 0, 0), 1), ("e", (0, 0, 0), -1),
    ("z", (0, 0, 1), 0), ("x", (0, 0, -1), 0),
    (" ", (0, 0, 0), 0),
])
def test_keyboard_mapping(key, linear, angular):
    msg = key_to_twist(key)
    assert (msg.linear.x, msg.linear.y, msg.linear.z) == linear
    assert msg.angular.z == angular


def test_discovery_all_missing_all_present_and_partial():
    assert set(missing_components({})) == {"camera", "lidar", "kinematics", "aruco"}
    full = {topic: True for topic in REQUIRED_TOPICS}
    assert missing_components(full) == []
    del full["/drone_sensors/point_cloud"]
    assert missing_components(full) == ["lidar"]


def test_inconsistent_camera_and_missing_tf_fail_clearly():
    full = {topic: True for topic in REQUIRED_TOPICS}
    del full["/drone_vision/camera_info"]
    with pytest.raises(RuntimeError, match="partially"):
        missing_components(full)
    full = {topic: True for topic in REQUIRED_TOPICS}
    del full["/tf"]
    with pytest.raises(RuntimeError, match="TF"):
        missing_components(full)
