"""ROS Image <-> OpenCV without cv_bridge.

The apt cv_bridge is built for NumPy 1.x; Ultralytics installs NumPy 2.x, which
makes cv_bridge crash. These two functions do the same job in plain NumPy.
"""
import cv2
import numpy as np
from sensor_msgs.msg import Image

_CH = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1, '8UC3': 3, '8UC1': 1}
_TO_BGR = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR, 'bgra8': cv2.COLOR_BGRA2BGR,
           'mono8': cv2.COLOR_GRAY2BGR, '8UC1': cv2.COLOR_GRAY2BGR}


def to_cv(msg):
    """sensor_msgs/Image -> BGR uint8 array."""
    ch = _CH.get(msg.encoding)
    if ch is None:
        raise ValueError(f'unsupported image encoding {msg.encoding}')
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch) if ch > 1 else a.reshape(msg.height, msg.width)
    conv = _TO_BGR.get(msg.encoding)
    return cv2.cvtColor(a, conv) if conv is not None else a.copy()


def to_msg(img, header=None):
    """BGR uint8 array -> sensor_msgs/Image (bgr8)."""
    img = np.ascontiguousarray(img)
    m = Image()
    if header is not None:
        m.header = header
    m.height, m.width = img.shape[:2]
    m.encoding, m.is_bigendian, m.step = 'bgr8', 0, img.shape[1] * 3
    m.data = img.tobytes()
    return m
