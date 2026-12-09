"""ROS bridge conversion tests; simulator and MSP clients are faked."""
import math
import sys
import types
from enum import Enum
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest


class FakeCaptureType(Enum):
    color = 0


api = types.ModuleType("agrotechsimapi")
api.SimClient = object
api.CaptureType = FakeCaptureType
sys.modules["agrotechsimapi"] = api
inav = types.ModuleType("inavmspapi")
inav.MultirotorControl = type("FakeControl", (), {})
transmitter = types.ModuleType("inavmspapi.transmitter")
transmitter.TCPTransmitter = object
sys.modules["inavmspapi"] = inav
sys.modules["inavmspapi.transmitter"] = transmitter

from builtin_interfaces.msg import Time
from sensor_msgs.msg import NavSatStatus
from computer_vision_functionality.get_point_cloud_by_lidar_from_sim_node import point_cloud_message
from computer_vision_functionality.scan_node import simulator_scan_angles, LaserScanNode
from computer_vision_functionality.telemetry_node import KinematicsNode, finite_vector
from computer_vision_functionality.recognition_of_aruco_marker_node import rotation_vector_to_quaternion
from computer_vision_functionality.gps_node import GpsNode


def test_point_cloud_preserves_binary_layout_and_frame():
    cloud = SimpleNamespace(
        frame_id="lidar_0_link", channel_count=2, points_per_channel=3,
        fields=({"name": "x", "offset": 0, "datatype": 7, "count": 1},),
        is_bigendian=False, point_step=24, row_step=72,
        data=bytes(range(144)), is_dense=False)
    stamp = Time(sec=42, nanosec=123)
    msg = point_cloud_message(cloud, stamp, "")
    assert (msg.height, msg.width, msg.point_step, msg.row_step) == (2, 3, 24, 72)
    assert msg.header.frame_id == "lidar_0_link"
    assert msg.header.stamp == stamp
    assert bytes(msg.data) == cloud.data
    assert (msg.fields[0].name, msg.fields[0].offset, msg.fields[0].datatype) == ("x", 0, 7)
    assert point_cloud_message(cloud, stamp, "sensor").header.frame_id == "sensor"


def test_laser_angles_match_simulator_trace_order():
    lo, hi, count = -math.pi / 2, math.pi / 2, 5
    sim_lo, sim_hi = simulator_scan_angles(lo, hi, count)
    step = (sim_hi - sim_lo) / (count - 1)
    # Simulator 1.2 begins at min + 2 steps, then advances clockwise.
    ros_angles = [-(sim_lo + (i + 2) * step) for i in reversed(range(count))]
    np.testing.assert_allclose(ros_angles, np.linspace(lo, hi, count))


def test_laserscan_reverses_ranges_and_has_requested_angles():
    node = object.__new__(LaserScanNode)
    params = dict(num_ranges=3, angle_min=-1.0, angle_max=1.0, range_min=0.1,
                  range_max=10.0, frame_id="laser")
    node.get_parameter = lambda name: SimpleNamespace(value=params[name])
    node.client = SimpleNamespace(get_laser_scan=Mock(return_value=[1.0, 2.0, 3.0]))
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=1)))
    node.pub = SimpleNamespace(publish=Mock())
    node.publish_data()
    msg = node.pub.publish.call_args.args[0]
    assert list(msg.ranges) == [3.0, 2.0, 1.0]
    assert msg.angle_increment == pytest.approx(1.0)
    assert (msg.angle_min, msg.angle_max) == (-1.0, 1.0)


def test_nonfinite_or_wrong_kinematics_are_rejected():
    with pytest.raises(ValueError):
        finite_vector({"location": [math.nan, 1, 2]}, "location", 3)
    with pytest.raises(ValueError):
        finite_vector({"location": [1, 2]}, "location", 3)


def test_kinematics_shares_stamp_frame_and_normalizes_orientation():
    node = object.__new__(KinematicsNode)
    node.client = SimpleNamespace(get_kinametics_data=lambda: {
        "location": [1, 2, 3], "orientation": [0, 0, 0, 2],
        "linear_velocity": [4, 5, 6], "angular_velocity": [7, 8, 9]})
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=12)))
    node.get_parameter = lambda name: SimpleNamespace(value={"frame_id": "odom", "child_frame_id": "base_link"}[name])
    node.pose_pub = SimpleNamespace(publish=Mock())
    node.velocity_pub = SimpleNamespace(publish=Mock())
    node.broadcaster = SimpleNamespace(sendTransform=Mock())
    node.publish_data()
    transform = node.broadcaster.sendTransform.call_args.args[0]
    assert transform.header.frame_id == "odom"
    assert transform.child_frame_id == "base_link"
    assert transform.transform.translation.x == 1
    assert transform.transform.rotation.w == 1
    pose = node.pose_pub.publish.call_args.args[0]
    velocity = node.velocity_pub.publish.call_args.args[0]
    assert pose.pose.orientation.w == 1.0
    assert pose.header == velocity.header
    assert velocity.twist.linear.x == 4.0


def test_rotation_vector_converts_to_quaternion():
    np.testing.assert_allclose(rotation_vector_to_quaternion(np.zeros(3)), [0, 0, 0, 1])
    np.testing.assert_allclose(rotation_vector_to_quaternion(np.array([0, 0, math.pi])),
                               [0, 0, 1, 0], atol=1e-12)


def test_gps_reports_no_fix_and_unknown_altitude():
    node = object.__new__(GpsNode)
    code = 106
    inav.MultirotorControl.MSPCodes = {"MSP_RAW_GPS": code}
    node.control = SimpleNamespace(
        send_RAW_msg=Mock(return_value=True), receive_msg=lambda: {"code": code},
        process_recv_data=lambda msg: 1,
        GPS_DATA={"fix": 0, "lat": 1, "lon": 2, "alt": 3})
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=1)))
    node.get_parameter = lambda name: SimpleNamespace(value="gps")
    node.last_error = None
    node.pub = SimpleNamespace(publish=Mock())
    node.poll()
    msg = node.pub.publish.call_args.args[0]
    assert msg.status.status == NavSatStatus.STATUS_NO_FIX
    assert math.isnan(msg.latitude) and math.isnan(msg.longitude) and math.isnan(msg.altitude)

def test_camera_publishes_true_bgr_and_marks_missing_calibration():
    from computer_vision_functionality.get_image_from_sim_node import ImageFromSimNode
    node = object.__new__(ImageFromSimNode)
    sample = np.zeros((2, 3, 4), dtype=np.uint8)
    sample[0, 0] = [1, 2, 3, 255]
    node.client = SimpleNamespace(get_camera_capture=lambda **kwargs: sample)
    node.camera_id = 0
    node.capture_type = FakeCaptureType.color
    node.frame_id = "camera"
    node.image_pub = SimpleNamespace(publish=Mock())
    node.info_pub = SimpleNamespace(publish=Mock())
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=1)))
    params = {"camera_matrix": [0.0] * 9, "distortion_coefficients": [0.0] * 5}
    node.get_parameter = lambda name: SimpleNamespace(value=params[name])
    node.publish_data()
    msg = node.image_pub.publish.call_args.args[0]
    info = node.info_pub.publish.call_args.args[0]
    assert msg.encoding == "bgr8"
    assert bytes(msg.data)[:3] == bytes([1, 2, 3])
    assert (info.width, info.height, info.k[0]) == (3, 2, 0.0)
    assert info.header == msg.header


def test_reconnect_discards_broken_client_and_waits(monkeypatch):
    from computer_vision_functionality import common
    node = object.__new__(common.SimulatorNode)
    old = SimpleNamespace(rpc_client=SimpleNamespace(close=Mock()))
    node.client = old
    node.next_attempt = 0.0
    node.reconnect_delay = 2.0
    node._last_error = None
    node.publish_data = Mock(side_effect=RuntimeError("disconnected"))
    logger = SimpleNamespace(warning=Mock(), info=Mock())
    node.get_logger = lambda: logger
    monkeypatch.setattr(common.time, "monotonic", lambda: 10.0)
    node.poll()
    old.rpc_client.close.assert_called_once()
    assert node.client is None and node.next_attempt == 12.0
    node.poll()
    assert node.publish_data.call_count == 1

def test_rgb_image_with_padding_decodes_to_bgr():
    from sensor_msgs.msg import Image
    from computer_vision_functionality.image_conversion import image_to_bgr
    msg = Image()
    msg.width, msg.height, msg.step = 2, 1, 8
    msg.encoding = "rgb8"
    msg.data = bytes([10, 20, 30, 40, 50, 60, 99, 99])
    np.testing.assert_array_equal(image_to_bgr(msg), [[[30, 20, 10], [60, 50, 40]]])


def test_image_conversion_rejects_bad_buffer_and_dtype():
    from sensor_msgs.msg import Image
    from computer_vision_functionality.image_conversion import array_to_image, image_to_bgr
    with pytest.raises(ValueError):
        array_to_image(np.zeros((2, 2, 3), dtype=np.float32), "bgr8")
    msg = Image()
    msg.width, msg.height, msg.step, msg.encoding = 2, 1, 6, "bgr8"
    msg.data = bytes([1, 2])
    with pytest.raises(ValueError):
        image_to_bgr(msg)

def test_aruco_detection_publishes_pose_only_with_real_calibration():
    import cv2
    from sensor_msgs.msg import CameraInfo
    from computer_vision_functionality.image_conversion import array_to_image
    from computer_vision_functionality.recognition_of_aruco_marker_node import RecognitionOfArucoMarker
    node = object.__new__(RecognitionOfArucoMarker)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    node.detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
    node.marker_size = 0.1
    node.warned_uncalibrated = False
    node.camera_info = None
    node.image_pub = SimpleNamespace(publish=Mock())
    node.marker_pub = SimpleNamespace(publish=Mock())
    node.broadcaster = None
    node.get_logger = lambda: SimpleNamespace(warning=Mock())
    canvas = np.full((300, 300, 3), 255, dtype=np.uint8)
    marker = cv2.aruco.generateImageMarker(dictionary, 12, 150)
    canvas[75:225, 75:225, :] = marker[:, :, None]
    image_msg = array_to_image(canvas, "bgr8")
    image_msg.header.frame_id = "camera"
    node.on_image(image_msg)
    assert node.marker_pub.publish.call_count == 0
    assert node.image_pub.publish.call_count == 1
    info = CameraInfo()
    info.width = info.height = 300
    info.header.frame_id = "camera"
    info.k = [200.0, 0.0, 150.0, 0.0, 200.0, 150.0, 0.0, 0.0, 1.0]
    info.d = [0.0] * 5
    node.on_info(info)
    node.on_image(image_msg)
    transform = node.marker_pub.publish.call_args.args[0]
    assert transform.child_frame_id == "marker_12"
    assert transform.transform.translation.z > 0
    q = transform.transform.rotation
    assert (q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w) == pytest.approx(1.0)

def test_lidar_mount_tf_uses_api_pose_and_frame():
    from computer_vision_functionality.get_point_cloud_by_lidar_from_sim_node import LidarReaderNode
    cloud = SimpleNamespace(
        frame_id="lidar_0_link", channel_count=1, points_per_channel=1,
        fields=({"name": "x", "offset": 0, "datatype": 7, "count": 1},),
        is_bigendian=False, point_step=24, row_step=24, data=bytes(24), is_dense=True,
        schema_version=2, sensor_position_body=[0.1, 0.2, 0.3],
        sensor_orientation_body=[0.0, 0.0, 0.0, 1.0], acquisition_deadline_missed=False)
    node = object.__new__(LidarReaderNode)
    node.client = SimpleNamespace(get_lidar_point_cloud=Mock(return_value=cloud))
    values = {"angle_below_zero": 0.2, "angle_above_zero": 0.2, "range_min": 0.1,
              "range_max": 10.0, "channel_count": 1, "points_per_channel": 1,
              "is_get_color": False, "frame_id": "", "parent_frame_id": "base_link"}
    node.get_parameter = lambda name: SimpleNamespace(value=values[name])
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=1)))
    node.pub = SimpleNamespace(publish=Mock())
    node.broadcaster = SimpleNamespace(sendTransform=Mock())
    node.publish_data()
    cloud_msg = node.pub.publish.call_args.args[0]
    transform = node.broadcaster.sendTransform.call_args.args[0]
    assert transform.header.frame_id == "base_link"
    assert transform.child_frame_id == cloud_msg.header.frame_id == "lidar_0_link"
    assert transform.header.stamp == cloud_msg.header.stamp
    assert transform.transform.translation.z == pytest.approx(0.3)

def test_rangefinder_no_hit_is_published_as_nan():
    from computer_vision_functionality.range_node import RangeNode
    node = object.__new__(RangeNode)
    values = {"sensor_id": 0, "range_min": 0.15, "range_max": 10.0,
              "field_of_view": 0.1, "frame_id": "range"}
    node.get_parameter = lambda name: SimpleNamespace(value=values[name])
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=1)))
    node.sensor_type = "rangefinder"
    node.client = SimpleNamespace(get_range_data=lambda **kwargs: -1.0)
    node.pub = SimpleNamespace(publish=Mock())
    node.publish_data()
    assert math.isnan(node.pub.publish.call_args.args[0].range)


def test_empty_first_scan_waits_without_publishing():
    node = object.__new__(LaserScanNode)
    values = {"num_ranges": 3, "angle_min": -1.0, "angle_max": 1.0,
              "range_min": 0.1, "range_max": 10.0}
    node.get_parameter = lambda name: SimpleNamespace(value=values[name])
    node.client = SimpleNamespace(get_laser_scan=Mock(return_value=[]))
    node.pub = SimpleNamespace(publish=Mock())
    node.get_logger = lambda: SimpleNamespace(info=Mock())
    node.publish_data()
    assert node.waiting_for_scan is True
    node.pub.publish.assert_not_called()

def test_radar_no_hit_is_published_as_nan():
    from computer_vision_functionality.range_node import RangeNode
    node = object.__new__(RangeNode)
    values = {"sensor_id": 0, "range_min": 0.15, "range_max": 10.0,
              "field_of_view": math.pi / 4}
    node.get_parameter = lambda name: SimpleNamespace(value=values[name])
    node.sensor_type = "radar"
    node.client = SimpleNamespace(get_radar_point=Mock(return_value=-1.0))
    node.pub = SimpleNamespace(publish=Mock())
    node.publish_data()
    assert math.isnan(node.pub.publish.call_args.args[0].data)
    assert node.client.get_radar_point.call_args.kwargs["base_angle"] == 45.0

def test_marker_translation_scales_with_configured_black_square_size():
    from sensor_msgs.msg import CameraInfo
    from std_msgs.msg import Header
    from computer_vision_functionality.recognition_of_aruco_marker_node import RecognitionOfArucoMarker
    node = object.__new__(RecognitionOfArucoMarker)
    node.marker_pub = SimpleNamespace(publish=Mock())
    node.broadcaster = None
    info = CameraInfo()
    info.k = [300.0, 0.0, 320.0, 0.0, 300.0, 240.0, 0.0, 0.0, 1.0]
    info.d = [0.0] * 5
    corners = [np.array([[[280.0, 200.0], [360.0, 200.0], [360.0, 280.0], [280.0, 280.0]]])]
    node.marker_size = 0.25
    node.publish_poses(corners, [12], info, Header())
    near = node.marker_pub.publish.call_args.args[0].transform.translation.z
    node.marker_size = 0.375
    node.publish_poses(corners, [12], info, Header())
    farther = node.marker_pub.publish.call_args.args[0].transform.translation.z
    assert near > 0
    assert farther == pytest.approx(near * 1.5)
