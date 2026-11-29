"""Unit tests for map_metadata helpers."""

from pathlib import Path

from washbot_decision.map_metadata import (
    build_metadata_fields,
    compute_map_hash,
    generate_map_id,
    next_map_version,
)


def test_generate_map_id():
    assert generate_map_id('washbay_001') == 'washbay_001'


def test_map_hash_stable(tmp_path: Path):
    yaml_path = tmp_path / 'map.yaml'
    image_path = tmp_path / 'map.pgm'
    yaml_path.write_text('image: map.pgm\nresolution: 0.05\n', encoding='utf-8')
    image_path.write_bytes(b'P5\n1 1\n255\n\x00')
    first = compute_map_hash(yaml_path, image_path)
    second = compute_map_hash(yaml_path, image_path)
    assert first == second
    assert len(first) == 64


def test_map_hash_changes_with_content(tmp_path: Path):
    yaml_path = tmp_path / 'map.yaml'
    image_path = tmp_path / 'map.pgm'
    yaml_path.write_text('image: map.pgm\n', encoding='utf-8')
    image_path.write_bytes(b'A')
    before = compute_map_hash(yaml_path, image_path)
    image_path.write_bytes(b'B')
    after = compute_map_hash(yaml_path, image_path)
    assert before != after


def test_version_increments_same_id():
    assert next_map_version('a', 1, 'a') == 2
    assert next_map_version('a', 1, 'b') == 1
    assert next_map_version(None, None, 'a') == 1


def test_build_metadata_fields(tmp_path: Path):
    yaml_path = tmp_path / 'washbay_001.yaml'
    image_path = tmp_path / 'washbay_001.pgm'
    yaml_path.write_text('image: washbay_001.pgm\n', encoding='utf-8')
    image_path.write_bytes(b'data')
    fields = build_metadata_fields(
        'washbay_001',
        yaml_path,
        image_path=image_path,
        previous={'map_id': 'washbay_001', 'map_version': 3},
    )
    assert fields['map_id'] == 'washbay_001'
    assert fields['map_version'] == 4
    assert len(fields['map_hash']) == 64
