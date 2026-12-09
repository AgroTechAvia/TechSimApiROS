"""Conversions for 8-bit ROS images without a cv_bridge/OpenCV ABI coupling."""
import cv2
import numpy as np
from sensor_msgs.msg import Image


def array_to_image(array, encoding):
    array = np.asarray(array)
    channels = {"mono8": 1, "bgr8": 3}.get(encoding)
    if channels is None or array.dtype != np.uint8:
        raise ValueError(f"Unsupported image dtype or encoding: {array.dtype}, {encoding}")
    if ((channels == 1 and array.ndim != 2) or
            (channels == 3 and (array.ndim != 3 or array.shape[2] != 3))):
        raise ValueError(f"Image shape {array.shape} does not match {encoding}")
    contiguous = np.ascontiguousarray(array)
    msg = Image()
    msg.height, msg.width = contiguous.shape[:2]
    msg.encoding = encoding
    msg.is_bigendian = False
    msg.step = msg.width * channels
    msg.data = contiguous.tobytes()
    return msg


def image_to_bgr(msg):
    channels = {"mono8": 1, "bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4}.get(msg.encoding)
    if channels is None:
        raise ValueError(f"Unsupported input image encoding: {msg.encoding}")
    if msg.step < msg.width * channels or len(msg.data) < msg.step * msg.height:
        raise ValueError("Invalid image dimensions or buffer")
    rows = np.frombuffer(msg.data, dtype=np.uint8, count=msg.height * msg.step)
    pixels = rows.reshape(msg.height, msg.step)[:, :msg.width * channels]
    if channels == 1:
        image = pixels.reshape(msg.height, msg.width)
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    image = pixels.reshape(msg.height, msg.width, channels)
    conversion = {"rgb8": cv2.COLOR_RGB2BGR, "bgra8": cv2.COLOR_BGRA2BGR,
                  "rgba8": cv2.COLOR_RGBA2BGR}.get(msg.encoding)
    return cv2.cvtColor(image, conversion) if conversion is not None else np.ascontiguousarray(image)