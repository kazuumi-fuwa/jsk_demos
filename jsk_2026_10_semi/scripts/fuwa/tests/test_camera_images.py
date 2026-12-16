"""Camera transport tests without a running ROS graph or model."""
import struct
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest
from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage, Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception.camera_images import decode_bgr, decode_depth, image_type


def compressed(fmt, pixels, header=b'', ext='.png'):
    ok, data = cv2.imencode(ext, pixels)
    assert ok
    return CompressedImage(format=fmt, data=header + data.tobytes())


def test_topic_selection():
    assert image_type('/color/image_raw/compressed') is CompressedImage
    assert image_type('/depth/image_rect_raw/compressedDepth') is CompressedImage
    assert image_type('/depth/image_rect_raw') is Image


def test_jpeg_bgr():
    pixels = np.full((16, 16, 3), (20, 90, 200), np.uint8)
    msg = compressed('rgb8; jpeg compressed bgr8', pixels, ext='.jpg')
    np.testing.assert_allclose(decode_bgr(msg, CvBridge()), pixels, atol=3)


@pytest.mark.parametrize('fmt,header', [
    ('16UC1; compressedDepth png', bytes(12)),
    ('16UC1; compressedDepth', bytes(12)),
    ('16UC1; png compressed ', b''),
])
def test_depth_units(fmt, header):
    pixels = np.array([[0, 1, 256, 1234, 65535]], np.uint16)
    encoding, depth = decode_depth(compressed(fmt, pixels, header), CvBridge())
    assert encoding == '16UC1' and depth.dtype == np.uint16
    np.testing.assert_array_equal(depth, pixels)


def test_inverse_depth():
    msg = compressed('32FC1; compressedDepth png', np.array([[0, 45, 95]], np.uint16),
                     struct.pack('=iff', 0, 100, -5))
    encoding, depth = decode_depth(msg, CvBridge())
    assert encoding == '32FC1' and depth.dtype == np.float32
    np.testing.assert_allclose(depth, [[np.nan, 2, 1]])


def test_reject_invalid_depth():
    for msg in [CompressedImage(format='16UC1; compressedDepth png', data=b'short'),
                compressed('16UC1; compressedDepth png', np.zeros((2, 2), np.uint8), bytes(12)),
                compressed('16UC1; compressedDepth rvl', np.zeros((2, 2), np.uint16), bytes(12))]:
        with pytest.raises(ValueError):
            decode_depth(msg, CvBridge())


def test_raw_replay():
    bridge = CvBridge()
    pixels = np.array([[1000]], np.uint16)
    _, depth = decode_depth(bridge.cv2_to_imgmsg(pixels, '16UC1'), bridge)
    np.testing.assert_array_equal(depth, pixels)
    rgb = np.array([[[10, 20, 30]]], np.uint8)
    np.testing.assert_array_equal(decode_bgr(bridge.cv2_to_imgmsg(rgb, 'rgb8'), bridge),
                                  rgb[:, :, ::-1])
