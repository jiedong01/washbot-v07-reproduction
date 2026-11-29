# Copyright 2026 WashBot Project Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Export occupancy-map preview PNGs with optional bag trajectory overlay.

Style contract (always used on Protocol 4.3 map save):
  - thin blue trajectory, small green/red start/stop dots
  - coordinates only inside a compact CJK legend (no floating labels)
  - outputs: ``{prefix}_preview.png`` and ``{prefix}_preview_trajectory.png``
"""

from __future__ import annotations

import math
import sqlite3
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

Pose2D = Tuple[float, float, float]


_CJK_FONT_CANDIDATES = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    "/usr/share/fonts/truetype/arphic/uming.ttc",
)


def quat_to_yaw(z: float, w: float) -> float:
    """Yaw from planar quaternion (x=y=0)."""
    return math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


def compose_map_base(mo: Pose2D, ob: Pose2D) -> Pose2D:
    """Compose map<-odom and odom<-base into map<-base."""
    mx, my, myaw = mo
    ox, oy, oyaw = ob
    cosine = math.cos(myaw)
    sine = math.sin(myaw)
    return (
        mx + cosine * ox - sine * oy,
        my + sine * ox + cosine * oy,
        myaw + oyaw,
    )


def parse_map_yaml(path: Path) -> Tuple[float, float, float]:
    """Return (resolution, origin_x, origin_y)."""
    resolution = origin_x = origin_y = None
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("resolution:"):
            resolution = float(line.split(":", 1)[1].strip())
        elif line.startswith("origin:"):
            inside = line.split(":", 1)[1].strip().strip("[]")
            parts = [part.strip() for part in inside.split(",")]
            origin_x = float(parts[0])
            origin_y = float(parts[1])
    if None in (resolution, origin_x, origin_y):
        raise ValueError(f"无法解析地图 yaml：{path}")
    return float(resolution), float(origin_x), float(origin_y)


def load_pgm(path: Path):
    """Load a binary P5 PGM as a PIL grayscale image."""
    from PIL import Image

    raw = path.read_bytes()
    if not raw.startswith(b"P5"):
        raise ValueError(f"期望二进制 PGM(P5)：{path}")
    index = 2

    def token() -> str:
        nonlocal index
        while index < len(raw) and raw[index:index + 1] in b" \t\r\n":
            index += 1
        if raw[index:index + 1] == b"#":
            while index < len(raw) and raw[index:index + 1] not in b"\n":
                index += 1
            return token()
        start = index
        while index < len(raw) and raw[index:index + 1] not in b" \t\r\n":
            index += 1
        return raw[start:index].decode()

    width = int(token())
    height = int(token())
    int(token())  # maxval
    if raw[index:index + 1] in b" \t\r\n":
        index += 1
    data = raw[index:index + width * height]
    if len(data) != width * height:
        raise ValueError(f"PGM 像素长度不匹配：{path}")
    return Image.frombytes("L", (width, height), bytes(data))


def world_to_pixel(
    x: float,
    y: float,
    origin_x: float,
    origin_y: float,
    resolution: float,
    height: int,
) -> Tuple[float, float]:
    """Map-frame metres to image pixel (u, v), v from top."""
    return (
        (x - origin_x) / resolution,
        height - 1 - (y - origin_y) / resolution,
    )


def _nearest_odom(
    odom_list: Sequence[Tuple[float, float, float, float]],
    timestamp: float,
) -> Tuple[float, float, float, float]:
    low = 0
    high = len(odom_list) - 1
    if timestamp <= odom_list[0][0]:
        return odom_list[0]
    if timestamp >= odom_list[-1][0]:
        return odom_list[-1]
    while low <= high:
        mid = (low + high) // 2
        if odom_list[mid][0] < timestamp:
            low = mid + 1
        else:
            high = mid - 1
    left = odom_list[high]
    right = odom_list[low]
    if abs(left[0] - timestamp) <= abs(right[0] - timestamp):
        return left
    return right


def find_bag_db3(bag_path: Optional[Path]) -> Optional[Path]:
    """Resolve a rosbag2 directory or .db3 file to a readable db3 path."""
    if bag_path is None:
        return None
    path = bag_path.expanduser()
    if path.is_file() and path.suffix == ".db3":
        return path
    if path.is_dir():
        matches = sorted(path.glob("*.db3"))
        if matches:
            return matches[0]
    return None


def extract_trajectory_from_bag(
    db3_path: Path,
    sample_every_n: int = 50,
    min_step_m: float = 0.03,
) -> Tuple[List[Pose2D], Pose2D, Pose2D]:
    """Return sparsified map-frame trajectory plus start/stop poses."""
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    connection = sqlite3.connect(f"file:{db3_path}?mode=ro", uri=True)
    topics = {
        name: topic_id
        for topic_id, name in connection.execute(
            "select id, name from topics"
        )
    }
    if "/tf" not in topics or "/odom" not in topics:
        raise ValueError("rosbag 缺少 /tf 或 /odom")

    odom_list: List[Tuple[float, float, float, float]] = []
    for timestamp, data in connection.execute(
        "select timestamp, data from messages where topic_id=? "
        "order by timestamp",
        (topics["/odom"],),
    ):
        message = deserialize_message(data, Odometry)
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        odom_list.append(
            (
                float(timestamp),
                float(position.x),
                float(position.y),
                quat_to_yaw(float(orientation.z), float(orientation.w)),
            )
        )
    if not odom_list:
        raise ValueError("rosbag /odom 为空")

    rows = list(
        connection.execute(
            """
            WITH numbered AS (
              SELECT timestamp, data,
                     ROW_NUMBER() OVER (ORDER BY timestamp) AS rn,
                     COUNT(*) OVER () AS total
              FROM messages WHERE topic_id=?
            )
            SELECT timestamp, data FROM numbered
            WHERE rn = 1 OR rn = total OR ((rn - 1) % ?) = 0
            ORDER BY rn
            """,
            (topics["/tf"], sample_every_n),
        )
    )

    dense: List[Pose2D] = []
    for timestamp, data in rows:
        message = deserialize_message(data, TFMessage)
        map_odom: Optional[Pose2D] = None
        for transform in message.transforms:
            if (
                transform.header.frame_id == "map"
                and transform.child_frame_id == "odom"
            ):
                translation = transform.transform.translation
                rotation = transform.transform.rotation
                map_odom = (
                    float(translation.x),
                    float(translation.y),
                    quat_to_yaw(float(rotation.z), float(rotation.w)),
                )
                break
        if map_odom is None:
            continue
        odom_pose = _nearest_odom(odom_list, float(timestamp))
        dense.append(compose_map_base(map_odom, odom_pose[1:]))

    if len(dense) < 1:
        raise ValueError("rosbag 中没有 map->odom")

    sparse: List[Pose2D] = [dense[0]]
    for pose in dense[1:]:
        previous = sparse[-1]
        if math.hypot(pose[0] - previous[0], pose[1] - previous[1]) >= min_step_m:
            sparse.append(pose)
    if sparse[-1] is not dense[-1]:
        sparse.append(dense[-1])
    return sparse, dense[0], dense[-1]


def path_length(trajectory: Sequence[Pose2D]) -> float:
    """Polyline length in metres."""
    total = 0.0
    for index in range(1, len(trajectory)):
        total += math.hypot(
            trajectory[index][0] - trajectory[index - 1][0],
            trajectory[index][1] - trajectory[index - 1][1],
        )
    return total


def _pick_cjk_font(size: int, bold: bool = False):
    """Return a PIL font that can render simplified Chinese."""
    from PIL import Image, ImageDraw, ImageFont

    candidates = list(_CJK_FONT_CANDIDATES)
    if bold:
        candidates = [
            "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
            *candidates,
        ]
    for path in candidates:
        font_path = Path(path)
        if not font_path.is_file():
            continue
        for face_index in (3, 0, 1, 2, 4):
            try:
                font = ImageFont.truetype(
                    str(font_path), size=size, index=face_index
                )
            except OSError:
                continue
            probe = Image.new("L", (32, 32), 255)
            ImageDraw.Draw(probe).text((2, 2), "起", font=font, fill=0)
            if probe.getextrema()[0] < 250:
                return font
    return ImageFont.load_default()


def render_preview_png(
    pgm_path: Path,
    yaml_path: Path,
    output_path: Path,
    trajectory: Optional[Sequence[Pose2D]] = None,
    start: Optional[Pose2D] = None,
    stop: Optional[Pose2D] = None,
    scale: int = 4,
) -> Path:
    """Write the styled preview PNG; trajectory overlay is optional."""
    from PIL import Image, ImageDraw

    image = load_pgm(pgm_path)
    resolution, origin_x, origin_y = parse_map_yaml(yaml_path)
    width, height = image.size
    rgb = image.convert("RGB").resize(
        (width * scale, height * scale), Image.NEAREST
    )
    draw = ImageDraw.Draw(rgb)
    font_title = _pick_cjk_font(13, bold=True)
    font_body = _pick_cjk_font(11, bold=False)

    def to_pixel(pose: Pose2D) -> Tuple[float, float]:
        u_value, v_value = world_to_pixel(
            pose[0], pose[1], origin_x, origin_y, resolution, height
        )
        return u_value * scale, v_value * scale

    length_m = 0.0
    sample_count = 0
    if trajectory and len(trajectory) >= 2:
        points = [to_pixel(pose) for pose in trajectory]
        draw.line(points, fill=(70, 145, 235), width=1)
        length_m = path_length(trajectory)
        sample_count = len(trajectory)
        if start is None:
            start = trajectory[0]
        if stop is None:
            stop = trajectory[-1]

    if start is not None and stop is not None:
        for pose, color in (
            (start, (0, 165, 50)),
            (stop, (205, 40, 40)),
        ):
            u_value, v_value = to_pixel(pose)
            radius = 2
            draw.ellipse(
                [
                    u_value - radius - 1,
                    v_value - radius - 1,
                    u_value + radius + 1,
                    v_value + radius + 1,
                ],
                outline=(255, 255, 255),
            )
            draw.ellipse(
                [
                    u_value - radius,
                    v_value - radius,
                    u_value + radius,
                    v_value + radius,
                ],
                fill=color,
            )

    if start is not None and stop is not None:
        lines = [
            "建图运动轨迹",
            "蓝线=轨迹  绿点=起点  红点=终点",
            f"起点  ({start[0]:.2f}, {start[1]:.2f})",
            f"终点  ({stop[0]:.2f}, {stop[1]:.2f})",
            f"采样 {sample_count}  路程 {length_m:.2f} m",
        ]
    else:
        lines = [
            "建图预览",
            "无 rosbag 轨迹（仅栅格）",
        ]

    padding = 5
    line_height = 14
    max_width = 0
    for index, text in enumerate(lines):
        font = font_title if index == 0 else font_body
        box = draw.textbbox((0, 0), text, font=font)
        max_width = max(max_width, box[2] - box[0])
    box_width = max_width + padding * 2
    box_height = padding * 2 + line_height * len(lines)
    draw.rectangle(
        [4, 4, 4 + box_width, 4 + box_height],
        fill=(255, 255, 255),
        outline=(70, 70, 70),
    )
    cursor_y = 4 + padding
    for index, text in enumerate(lines):
        font = font_title if index == 0 else font_body
        color = (25, 25, 25)
        if index == 2 and start is not None:
            color = (0, 115, 35)
        if index == 3 and stop is not None:
            color = (150, 25, 25)
        draw.text((4 + padding, cursor_y), text, fill=color, font=font)
        cursor_y += line_height

    output_path.parent.mkdir(parents=True, exist_ok=True)
    rgb.save(output_path)
    return output_path


def export_map_previews(
    prefix: Path,
    bag_path: Optional[Path] = None,
) -> List[Path]:
    """
    Write standard preview PNGs next to a saved map prefix.

    Always writes ``{prefix}_preview.png``.
    When a usable bag exists, also writes ``{prefix}_preview_trajectory.png``
    with the thin trajectory / legend style. If bag parsing fails, still
    writes a trajectory-named PNG that falls back to the plain preview style
    with a legend note (never blocks map save).
    """
    prefix = prefix.expanduser()
    yaml_path = Path(str(prefix) + ".yaml")
    pgm_path = Path(str(prefix) + ".pgm")
    if not yaml_path.is_file() or not pgm_path.is_file():
        raise ValueError(f"缺少地图栅格：{yaml_path} / {pgm_path}")

    plain_path = Path(str(prefix) + "_preview.png")
    trajectory_path = Path(str(prefix) + "_preview_trajectory.png")
    outputs: List[Path] = []

    render_preview_png(pgm_path, yaml_path, plain_path)
    outputs.append(plain_path)

    db3 = find_bag_db3(bag_path)
    trajectory: Optional[List[Pose2D]] = None
    start: Optional[Pose2D] = None
    stop: Optional[Pose2D] = None
    if db3 is not None:
        try:
            trajectory, start, stop = extract_trajectory_from_bag(db3)
        except Exception as error:  # noqa: BLE001 - save must not fail
            # Keep export non-fatal; annotate plain-style with note via no traj.
            print(f"[WARN] 轨迹预览跳过：{error}")
            trajectory = None
            start = None
            stop = None

    render_preview_png(
        pgm_path,
        yaml_path,
        trajectory_path,
        trajectory=trajectory,
        start=start,
        stop=stop,
    )
    outputs.append(trajectory_path)
    return outputs
