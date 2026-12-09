"""Exercise the published API 1.2.0 image pipeline with pinned OpenCV 4."""
import cv2
import numpy as np
from unittest.mock import Mock

from agrotechsimapi import CaptureType, HighLevelSimClient, SimClient, process_aruco, process_blob
from cv_bridge import CvBridge

assert cv2.__version__.startswith("4."), f"Unexpected OpenCV {cv2.__version__}"
assert hasattr(cv2.aruco, "ArucoDetector"), "OpenCV ArUco module is missing"

# Exercise the real API decoder and every capture type with fake RPC data.
client = object.__new__(SimClient)
raw = np.full((360, 480, 4), [10, 20, 200, 255], dtype=np.uint8).tobytes()
client.rpc_client = Mock()
client.rpc_client.call.return_value = raw
expected_modes = {
    CaptureType.color: (0, 0), CaptureType.thermal: (1, 0),
    CaptureType.depth: (2, 0), CaptureType.spectrum_color: (3, 0),
    CaptureType.spectrum_NIR: (3, 1), CaptureType.spectrum_SWIR: (3, 2),
    CaptureType.spectrum_RE: (3, 3), CaptureType.spectrum_R: (3, 4),
    CaptureType.spectrum_G: (3, 5), CaptureType.spectrum_B: (3, 6),
}
for mode, (index, parameter) in expected_modes.items():
    img = client.get_camera_capture(camera_id=2, type=mode)
    assert img.shape == (480, 640, 3) and img.dtype == np.uint8
    client.rpc_client.call.assert_called_with("getCameraCapture", 2, index, parameter)
    assert img[0, 0, 2] > img[0, 0, 0], "BGR channel order changed"
client.rpc_client.call.return_value = [0]
assert client.get_camera_capture() is None

# Test the public recognition API at its intended 320x240 resolution.
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
marker = cv2.aruco.generateImageMarker(dictionary, 12, 100)
frame = np.full((240, 320, 3), 255, dtype=np.uint8)
frame[60:160, 110:210, :] = marker[:, :, None]
markers, camera_poses, annotated = process_aruco(frame.copy())
assert [item["id"] for item in markers] == [12]
assert [item["id"] for item in camera_poses] == [12]
assert annotated.shape == frame.shape
assert np.isfinite(list(markers[0]["pose"]["position"].values())).all()

# Reuse the high-level processing callback without connecting to MSP/control.
high = object.__new__(HighLevelSimClient)
high._sim_img = cv2.resize(frame, (640, 480), interpolation=cv2.INTER_NEAREST)
high.image_processing_callback()
assert [item["id"] for item in high.getArucos()] == [12]
assert high.getArucosImage().shape == (480, 640, 3)
assert [item["id"] for item in high.getCameraPoseAruco()] == [12]

# Blank frame and color blob are normal inputs too.
empty_markers, empty_camera_poses, empty_annotated = process_aruco(
    np.full((240, 320, 3), 255, dtype=np.uint8))
assert empty_markers == [] and empty_camera_poses == [] and empty_annotated is None
blobs_frame = np.zeros((240, 320, 3), dtype=np.uint8)
blobs_frame[40:100, 50:110] = [0, 0, 255]
blobs, blob_img = process_blob(blobs_frame)
assert any(blob["id"] == "0" for blob in blobs) and blob_img is not None

# Conversion through ROS cv_bridge and the API's JPEG stream encoding.
bridge = CvBridge()
msg = bridge.cv2_to_imgmsg(img, encoding="bgr8")
assert np.array_equal(bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8"), img)
ok, encoded = cv2.imencode(".jpg", img)
assert ok and cv2.imdecode(encoded, cv2.IMREAD_COLOR).shape == img.shape

print("PASS: OpenCV", cv2.__version__, "- 10 API capture modes, ArUco, blobs, high-level processing, ROS image and JPEG")