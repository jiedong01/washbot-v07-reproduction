#!/usr/bin/env python3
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

"""Tests for styled map preview export."""

from pathlib import Path

from washbot_bringup import map_preview_export as preview


def _write_tiny_map(prefix: Path) -> None:
    """Write a tiny valid PGM + yaml for preview rendering."""
    width, height = 8, 10
    pixels = bytes([205] * (width * height))
    Path(str(prefix) + ".pgm").write_bytes(
        f"P5\n{width} {height}\n255\n".encode("ascii") + pixels
    )
    Path(str(prefix) + ".yaml").write_text(
        "image: map.pgm\nresolution: 0.05\norigin: [-0.2, -0.25, 0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
        encoding="utf-8",
    )


def test_export_map_previews_without_bag(tmp_path):
    """Save always writes plain and trajectory-named preview PNGs."""
    prefix = tmp_path / "office_map"
    _write_tiny_map(prefix)

    outputs = preview.export_map_previews(prefix, bag_path=None)

    assert [path.name for path in outputs] == [
        "office_map_preview.png",
        "office_map_preview_trajectory.png",
    ]
    for path in outputs:
        assert path.is_file()
        assert path.stat().st_size > 0


def test_render_preview_with_trajectory_legend(tmp_path):
    """Trajectory overlay keeps coords in the legend style contract."""
    prefix = tmp_path / "loop"
    _write_tiny_map(prefix)
    pgm = Path(str(prefix) + ".pgm")
    yaml_path = Path(str(prefix) + ".yaml")
    out = tmp_path / "loop_preview_trajectory.png"
    trajectory = [
        (0.0, 0.0, 0.0),
        (0.1, 0.0, 0.0),
        (0.1, 0.1, 0.5),
        (0.0, 0.1, 1.0),
        (0.0, 0.0, 0.0),
    ]

    preview.render_preview_png(
        pgm,
        yaml_path,
        out,
        trajectory=trajectory,
        start=trajectory[0],
        stop=trajectory[-1],
    )

    assert out.is_file()
    assert out.stat().st_size > 100
