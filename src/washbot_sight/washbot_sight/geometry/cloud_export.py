"""Export tagged map-frame vehicle-parts clouds to PLY/PCD."""

from __future__ import annotations

import json
import struct
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField


def parse_tagged_pointcloud2(
    message: PointCloud2,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Parse PointCloud2 with fields x,y,z,rgb,tag (point_step=20)."""
    if message.point_step < 20 or message.width <= 0:
        return (
            np.zeros((0, 3), dtype=np.float32),
            np.zeros((0, 3), dtype=np.uint8),
            np.zeros(0, dtype=np.uint8),
        )
    field_by_name = {field.name: field for field in message.fields}
    for required in ('x', 'y', 'z'):
        if required not in field_by_name:
            raise ValueError(f'PointCloud2 missing field {required}')

    count = int(message.width) * int(max(message.height, 1))
    points = np.zeros((count, 3), dtype=np.float32)
    colors = np.zeros((count, 3), dtype=np.uint8)
    tags = np.zeros(count, dtype=np.uint8)
    data = bytes(message.data)
    step = int(message.point_step)
    has_rgb = 'rgb' in field_by_name
    has_tag = 'tag' in field_by_name
    for index in range(count):
        offset = index * step
        x, y, z = struct.unpack_from('<fff', data, offset)
        points[index] = (x, y, z)
        if has_rgb:
            rgb_offset = offset + int(field_by_name['rgb'].offset)
            (rgb_packed,) = struct.unpack_from('<I', data, rgb_offset)
            colors[index, 0] = (rgb_packed >> 16) & 0xFF
            colors[index, 1] = (rgb_packed >> 8) & 0xFF
            colors[index, 2] = rgb_packed & 0xFF
        if has_tag:
            tag_offset = offset + int(field_by_name['tag'].offset)
            (tag_value,) = struct.unpack_from('<B', data, tag_offset)
            tags[index] = tag_value
    finite = np.isfinite(points).all(axis=1)
    return points[finite], colors[finite], tags[finite]


def write_ply_ascii(
    path: Path,
    points: np.ndarray,
    colors: np.ndarray,
    tags: np.ndarray | None = None,
) -> Path:
    points = np.asarray(points, dtype=np.float64)
    colors = np.asarray(colors, dtype=np.uint8)
    include_tag = tags is not None
    if include_tag:
        tags = np.asarray(tags, dtype=np.uint8).reshape(-1)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8') as handle:
        handle.write('ply\nformat ascii 1.0\n')
        handle.write(f'element vertex {len(points)}\n')
        handle.write('property float x\nproperty float y\nproperty float z\n')
        handle.write('property uchar red\nproperty uchar green\nproperty uchar blue\n')
        if include_tag:
            handle.write('property uchar tag\n')
        handle.write('end_header\n')
        for index, point in enumerate(points):
            red, green, blue = colors[index]
            if include_tag:
                handle.write(
                    f'{point[0]:.6f} {point[1]:.6f} {point[2]:.6f} '
                    f'{int(red)} {int(green)} {int(blue)} {int(tags[index])}\n'
                )
            else:
                handle.write(
                    f'{point[0]:.6f} {point[1]:.6f} {point[2]:.6f} '
                    f'{int(red)} {int(green)} {int(blue)}\n'
                )
    return path


def write_pcd_ascii(
    path: Path,
    points: np.ndarray,
    colors: np.ndarray,
    tags: np.ndarray | None = None,
) -> Path:
    points = np.asarray(points, dtype=np.float64)
    colors = np.asarray(colors, dtype=np.uint8)
    include_tag = tags is not None
    if include_tag:
        tags = np.asarray(tags, dtype=np.uint8).reshape(-1)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = ['x', 'y', 'z', 'rgb']
    sizes = ['4', '4', '4', '4']
    types = ['F', 'F', 'F', 'U']
    counts = ['1', '1', '1', '1']
    if include_tag:
        fields.append('tag')
        sizes.append('1')
        types.append('U')
        counts.append('1')
    with path.open('w', encoding='utf-8') as handle:
        handle.write('# .PCD v0.7 - WashBot tagged vehicle parts cloud\n')
        handle.write('VERSION 0.7\n')
        handle.write(f'FIELDS {" ".join(fields)}\n')
        handle.write(f'SIZE {" ".join(sizes)}\n')
        handle.write(f'TYPE {" ".join(types)}\n')
        handle.write(f'COUNT {" ".join(counts)}\n')
        handle.write(f'WIDTH {len(points)}\n')
        handle.write('HEIGHT 1\n')
        handle.write('VIEWPOINT 0 0 0 1 0 0 0\n')
        handle.write(f'POINTS {len(points)}\n')
        handle.write('DATA ascii\n')
        for index, point in enumerate(points):
            red, green, blue = colors[index]
            rgb_packed = (int(red) << 16) | (int(green) << 8) | int(blue)
            if include_tag:
                handle.write(
                    f'{point[0]:.6f} {point[1]:.6f} {point[2]:.6f} '
                    f'{rgb_packed} {int(tags[index])}\n'
                )
            else:
                handle.write(
                    f'{point[0]:.6f} {point[1]:.6f} {point[2]:.6f} {rgb_packed}\n'
                )
    return path


def export_tagged_cloud(
    *,
    output_dir: Path | str,
    stem: str,
    points: np.ndarray,
    colors: np.ndarray,
    tags: np.ndarray,
    formats: Iterable[str] = ('ply', 'pcd'),
    frame_id: str = 'map',
    extra_meta: dict | None = None,
) -> dict[str, str]:
    """Write cloud files and a small JSON sidecar. Returns path map."""
    directory = Path(output_dir).expanduser()
    directory.mkdir(parents=True, exist_ok=True)
    points = np.asarray(points)
    colors = np.asarray(colors)
    tags = np.asarray(tags).reshape(-1)
    if len(points) == 0:
        raise ValueError('empty cloud: nothing to export')

    written: dict[str, str] = {}
    format_set = {item.strip().lower() for item in formats if item.strip()}
    if 'ply' in format_set:
        ply_path = write_ply_ascii(directory / f'{stem}.ply', points, colors, tags)
        written['ply'] = str(ply_path)
    if 'pcd' in format_set:
        pcd_path = write_pcd_ascii(directory / f'{stem}.pcd', points, colors, tags)
        written['pcd'] = str(pcd_path)

    meta = {
        'stem': stem,
        'frame_id': frame_id,
        'point_count': int(len(points)),
        'generated_at_utc': datetime.now(timezone.utc).isoformat(),
        'files': written,
        'tag_histogram': {
            str(int(tag)): int(count)
            for tag, count in zip(*np.unique(tags, return_counts=True))
        },
    }
    if extra_meta:
        meta.update(extra_meta)
    meta_path = directory / f'{stem}.json'
    meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    written['json'] = str(meta_path)
    return written
