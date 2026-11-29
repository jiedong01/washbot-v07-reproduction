"""Map identity helpers for product-layer waypoints.

map_hash is derived from map YAML + occupancy image content (SHA-256), never
from mtime or random UUIDs. map_id is the logical product identity; map_version
increments when the same map_id is saved again.
"""

from __future__ import annotations

import hashlib
import os
import re
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import yaml

MAP_ID_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]*$')


def sha256_file(path: Path) -> str:
    """Return the SHA-256 digest of one file."""
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def compute_map_hash(yaml_path: Path, image_path: Path) -> str:
    """Stable content hash of map YAML + occupancy image."""
    yaml_path = Path(yaml_path)
    image_path = Path(image_path)
    if not yaml_path.is_file():
        raise FileNotFoundError('map yaml missing: %s' % yaml_path)
    if not image_path.is_file():
        raise FileNotFoundError('map image missing: %s' % image_path)
    combined = hashlib.sha256()
    combined.update(sha256_file(yaml_path).encode('ascii'))
    combined.update(b'\n')
    combined.update(sha256_file(image_path).encode('ascii'))
    return combined.hexdigest()


def generate_map_id(map_name: str) -> str:
    """First-version map_id: sanitized map_name."""
    name = str(map_name).strip()
    if not MAP_ID_PATTERN.fullmatch(name):
        raise ValueError('map_name is not a valid map_id: %s' % map_name)
    return name


def resolve_map_image_path(yaml_path: Path) -> Path:
    """Resolve occupancy image path declared by a map YAML."""
    yaml_path = Path(yaml_path)
    with yaml_path.open('r', encoding='utf-8') as stream:
        payload = yaml.safe_load(stream) or {}
    image = payload.get('image')
    if not image:
        raise ValueError('map yaml has no image field: %s' % yaml_path)
    image_path = Path(str(image))
    if not image_path.is_absolute():
        image_path = yaml_path.parent / image_path
    return image_path


def next_map_version(
    previous_map_id: Optional[str],
    previous_version: Optional[int],
    map_id: str,
) -> int:
    """Increment version when map_id is reused; otherwise start at 1."""
    if previous_map_id == map_id and previous_version is not None:
        return int(previous_version) + 1
    return 1


def load_map_metadata(path: Path) -> Dict[str, Any]:
    """Load metadata dict from a geometry/metadata YAML file."""
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(str(path))
    with path.open('r', encoding='utf-8') as stream:
        payload = yaml.safe_load(stream) or {}
    if not isinstance(payload, dict):
        raise ValueError('metadata root must be a mapping: %s' % path)
    return payload


def save_map_metadata(path: Path, payload: Dict[str, Any]) -> None:
    """Atomically write metadata YAML."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    with temporary.open('w', encoding='utf-8') as stream:
        yaml.safe_dump(payload, stream, allow_unicode=True, sort_keys=False)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def extract_identity(payload: Dict[str, Any]) -> Tuple[str, str, int]:
    """Return (map_id, map_hash, map_version) from a metadata payload."""
    map_id = str(payload.get('map_id') or '').strip()
    map_hash = str(payload.get('map_hash') or '').strip()
    version = payload.get('map_version', 0)
    if not map_id or not map_hash:
        raise ValueError('map_id/map_hash missing from metadata')
    return map_id, map_hash, int(version)


def build_metadata_fields(
    map_name: str,
    yaml_path: Path,
    image_path: Optional[Path] = None,
    previous: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Compute identity fields for a newly saved map."""
    map_id = generate_map_id(map_name)
    yaml_path = Path(yaml_path)
    if image_path is None:
        image_path = resolve_map_image_path(yaml_path)
    map_hash = compute_map_hash(yaml_path, Path(image_path))
    previous = previous or {}
    previous_id = previous.get('map_id')
    previous_version = previous.get('map_version')
    version = next_map_version(
        str(previous_id) if previous_id is not None else None,
        int(previous_version) if previous_version is not None else None,
        map_id,
    )
    return {
        'map_id': map_id,
        'map_hash': map_hash,
        'map_version': version,
    }
