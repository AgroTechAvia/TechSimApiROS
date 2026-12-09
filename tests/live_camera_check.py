"""Read-only camera capture smoke test against an active simulator."""
import argparse
import time

import cv2
import numpy as np
from agrotechsimapi import CaptureType, SimClient, process_aruco

parser = argparse.ArgumentParser()
parser.add_argument("--host", required=True)
parser.add_argument("--port", type=int, default=8080)
parser.add_argument("--camera-id", type=int, default=0)
args = parser.parse_args()
assert cv2.__version__.startswith("4."), f"Unexpected OpenCV {cv2.__version__}"
client = SimClient(address=args.host, port=args.port)
try:
    for mode in CaptureType:
        frame = None
        for attempt in range(3):
            frame = client.get_camera_capture(camera_id=args.camera_id, type=mode)
            if frame is not None:
                break
            time.sleep(0.1)
        if frame is None:
            raise RuntimeError(f"No frame for {mode.name}")
        assert frame.shape == (480, 640, 3) and frame.dtype == np.uint8
        print(f"{mode.name}: {frame.shape} {frame.dtype}", flush=True)
        time.sleep(0.1)
    frame = client.get_camera_capture(camera_id=args.camera_id, type=CaptureType.color)
    if frame is not None:
        resized = cv2.resize(frame, (320, 240))
        markers, _, _ = process_aruco(resized)
        print(f"ArUco detections in current view: {[m['id'] for m in markers]}", flush=True)
    print("PASS: live simulator camera capture modes with OpenCV", cv2.__version__, flush=True)
finally:
    client.rpc_client.close()