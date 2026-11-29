"""Minimal ROS Image conversion without cv_bridge copies or hidden resizing."""

from __future__ import annotations

import sys

import numpy as np
from sensor_msgs.msg import Image


def stamp_to_nanoseconds(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _color_image_to_bgr(message: Image) -> np.ndarray:
    encoding = message.encoding.upper()
    if message.width <= 0 or message.height <= 0:
        raise ValueError('image dimensions must be positive')
    expected_step = message.width * 3
    if message.step < expected_step:
        raise ValueError('invalid color image row step')
    expected_bytes = int(message.step) * int(message.height)
    if len(message.data) < expected_bytes:
        raise ValueError('image data is shorter than step*height')
    array = np.frombuffer(message.data, dtype=np.uint8, count=expected_bytes)
    array = array.reshape(message.height, message.step)
    array = array[:, :expected_step].reshape(message.height, message.width, 3)
    if encoding == 'BGR8':
        return np.array(array, copy=True)
    return np.array(array[:, :, ::-1], copy=True)


def image_to_array(message: Image) -> np.ndarray:
    encoding = message.encoding.upper()
    if encoding in ('MONO8', '8UC1'):
        dtype = np.dtype(np.uint8)
    elif encoding in ('16UC1', 'MONO16'):
        dtype = np.dtype(np.uint16)
    elif encoding == '32FC1':
        dtype = np.dtype(np.float32)
    elif encoding in ('BGR8', 'RGB8'):
        return _color_image_to_bgr(message)
    else:
        raise ValueError(f'unsupported image encoding: {message.encoding}')
    if message.width <= 0 or message.height <= 0:
        raise ValueError('image dimensions must be positive')
    if message.step < message.width * dtype.itemsize \
            or message.step % dtype.itemsize != 0:
        raise ValueError('invalid image row step')
    expected_bytes = int(message.step) * int(message.height)
    if len(message.data) < expected_bytes:
        raise ValueError('image data is shorter than step*height')
    byte_order = '>' if message.is_bigendian else '<'
    typed = np.frombuffer(
        message.data, dtype=dtype.newbyteorder(byte_order), count=(
            message.step // dtype.itemsize) * message.height)
    array = typed.reshape(message.height, message.step // dtype.itemsize)
    array = array[:, :message.width]
    native_big = sys.byteorder == 'big'
    if bool(message.is_bigendian) != native_big and dtype.itemsize > 1:
        array = array.byteswap().newbyteorder()
    return np.array(array, copy=True)


def mono8_message(array: np.ndarray, header) -> Image:
    values = np.asarray(array)
    if values.ndim != 2:
        raise ValueError('debug mask must be 2D')
    output = Image()
    output.header = header
    output.height = int(values.shape[0])
    output.width = int(values.shape[1])
    output.encoding = 'mono8'
    output.is_bigendian = False
    output.step = output.width
    output.data = np.ascontiguousarray(values, dtype=np.uint8).tobytes()
    return output
