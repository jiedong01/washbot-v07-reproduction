"""Build sensor_msgs/PointCloud2 messages with x,y,z,rgb,tag fields."""

from __future__ import annotations

import struct

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


def build_tagged_point_cloud2(
    *,
    header: Header,
    points_map: np.ndarray,
    colors_rgb: np.ndarray,
    tags: np.ndarray,
) -> PointCloud2:
    points = np.asarray(points_map, dtype=np.float32)
    colors = np.asarray(colors_rgb, dtype=np.uint8)
    tag_values = np.asarray(tags, dtype=np.uint8).reshape(-1)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('points_map must have shape Nx3')
    if len(points) != len(colors) or len(points) != len(tag_values):
        raise ValueError('points/colors/tags length mismatch')

    message = PointCloud2()
    message.header = header
    message.height = 1
    message.width = int(len(points))
    message.is_bigendian = False
    message.is_dense = True
    message.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='rgb', offset=12, datatype=PointField.UINT32, count=1),
        PointField(name='tag', offset=16, datatype=PointField.UINT8, count=1),
    ]
    point_step = 20
    message.point_step = point_step
    message.row_step = point_step * message.width

    buffer = bytearray(message.row_step)
    for index in range(message.width):
        offset = index * point_step
        x, y, z = points[index]
        red, green, blue = colors[index]
        rgb_packed = (int(red) << 16) | (int(green) << 8) | int(blue)
        struct.pack_into(
            '<fffIB3x', buffer, offset,
            float(x), float(y), float(z), rgb_packed, int(tag_values[index]),
        )
    message.data = bytes(buffer)
    return message
