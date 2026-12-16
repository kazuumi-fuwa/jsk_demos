"""Decode ROS camera transports while keeping the original message headers."""
import struct

import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage, Image

# compressed_depth_image_transport::ConfigHeader (format, depthParam[2]).
_DEPTH_HEADER = struct.Struct('=iff')
_PNG = b'\x89PNG\r\n\x1a\n'


def image_type(topic):
    return CompressedImage if topic.endswith(('/compressed', '/compressedDepth')) else Image


def decode_bgr(msg, bridge):
    if isinstance(msg, Image):
        return bridge.imgmsg_to_cv2(msg, 'bgr8').copy()
    frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if frame is None:
        raise ValueError('Invalid compressed color image')
    return frame


def decode_depth(msg, bridge):
    """Return (encoding, depth) in original units. Never use JPEG for depth."""
    if isinstance(msg, Image):
        if msg.encoding not in ('16UC1', '32FC1'):
            raise ValueError(f'Unsupported depth encoding: {msg.encoding}')
        return msg.encoding, bridge.imgmsg_to_cv2(msg, 'passthrough').copy()

    encoding, _, transport = msg.format.partition(';')
    transport = transport.strip()
    data = memoryview(msg.data)
    if transport in ('compressedDepth', 'compressedDepth png'):
        if len(data) <= _DEPTH_HEADER.size:
            raise ValueError('Truncated compressedDepth header')
        _, a, b = _DEPTH_HEADER.unpack_from(data)
        data = data[_DEPTH_HEADER.size:]
    elif encoding != '16UC1' or not transport.startswith('png compressed'):
        raise ValueError(f'Expected PNG depth, received {msg.format!r}')

    if data[:8] != _PNG:
        raise ValueError('Expected PNG depth payload')
    depth = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
    if depth is None or depth.dtype != np.uint16 or depth.ndim != 2:
        raise ValueError('Expected single-channel 16-bit PNG depth')
    if encoding == '16UC1':
        return encoding, depth
    if encoding == '32FC1':
        # compressedDepth stores quantized inverse depth, with zero for invalid pixels.
        meters = np.full(depth.shape, np.nan, np.float32)
        np.divide(a, depth.astype(np.float32) - b, out=meters, where=depth != 0)
        return encoding, meters
    raise ValueError(f'Unsupported depth encoding: {encoding}')
