"""YAML waypoint persistence bound to map_id / map_hash / map_version."""

from __future__ import annotations

import os
import re
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml

from .map_metadata import extract_identity

WAYPOINT_NAME_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]*$')
ERROR_MAP_MISMATCH = 'WAYPOINT_MAP_MISMATCH'
ERROR_NAME_EXISTS = 'WAYPOINT_EXISTS'
ERROR_NOT_FOUND = 'WAYPOINT_NOT_FOUND'
ERROR_INVALID_NAME = 'WAYPOINT_INVALID_NAME'
ERROR_NO_LOCALIZATION = 'WAYPOINT_NO_LOCALIZATION'
ERROR_NO_MAP = 'WAYPOINT_NO_MAP'


PoseXYZ = Tuple[float, float, float]


def validate_waypoint_name(name: str) -> None:
    if not WAYPOINT_NAME_PATTERN.fullmatch(str(name).strip()):
        raise ValueError(ERROR_INVALID_NAME)


class WaypointStore:
    """In-memory + YAML store for one map's product waypoints."""

    def __init__(self, data_dir: Path) -> None:
        self.data_dir = Path(data_dir)
        self.data_dir.mkdir(parents=True, exist_ok=True)
        self.map_id: Optional[str] = None
        self.map_hash: Optional[str] = None
        self.map_version: int = 0
        self.waypoints: Dict[str, PoseXYZ] = {}
        self.path: Optional[Path] = None

    def file_for(self, map_id: str) -> Path:
        return self.data_dir / ('%s.yaml' % map_id)

    def load_for_map(
        self,
        map_id: str,
        map_hash: str,
        map_version: int,
        require_hash_match: bool = True,
    ) -> None:
        path = self.file_for(map_id)
        self.path = path
        if not path.is_file():
            self.map_id = map_id
            self.map_hash = map_hash
            self.map_version = int(map_version)
            self.waypoints = {}
            return
        with path.open('r', encoding='utf-8') as stream:
            payload = yaml.safe_load(stream) or {}
        stored_id, stored_hash, stored_version = extract_identity(payload)
        if stored_id != map_id:
            raise ValueError(ERROR_MAP_MISMATCH)
        if require_hash_match and stored_hash != map_hash:
            raise ValueError(ERROR_MAP_MISMATCH)
        self.map_id = stored_id
        self.map_hash = stored_hash
        self.map_version = int(stored_version)
        waypoints = payload.get('waypoints') or {}
        parsed: Dict[str, PoseXYZ] = {}
        for name, value in waypoints.items():
            if isinstance(value, dict):
                parsed[str(name)] = (
                    float(value['x']),
                    float(value['y']),
                    float(value.get('yaw', 0.0)),
                )
            elif isinstance(value, (list, tuple)) and len(value) >= 2:
                parsed[str(name)] = (
                    float(value[0]),
                    float(value[1]),
                    float(value[2]) if len(value) > 2 else 0.0,
                )
        self.waypoints = parsed

    def bind_empty(self, map_id: str, map_hash: str, map_version: int) -> None:
        self.map_id = map_id
        self.map_hash = map_hash
        self.map_version = int(map_version)
        self.waypoints = {}
        self.path = self.file_for(map_id)

    def save(self) -> None:
        if self.map_id is None or self.map_hash is None or self.path is None:
            raise ValueError(ERROR_NO_MAP)
        payload: Dict[str, Any] = {
            'map_id': self.map_id,
            'map_hash': self.map_hash,
            'map_version': int(self.map_version),
            'waypoints': {
                name: {'x': pose[0], 'y': pose[1], 'yaw': pose[2]}
                for name, pose in sorted(self.waypoints.items())
            },
        }
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix(self.path.suffix + '.tmp')
        with temporary.open('w', encoding='utf-8') as stream:
            yaml.safe_dump(payload, stream, allow_unicode=True, sort_keys=False)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, self.path)

    def upsert(
        self,
        name: str,
        pose: PoseXYZ,
        allow_overwrite: bool,
    ) -> None:
        validate_waypoint_name(name)
        if self.map_id is None:
            raise ValueError(ERROR_NO_MAP)
        exists = name in self.waypoints
        if exists and not allow_overwrite:
            raise ValueError(ERROR_NAME_EXISTS)
        self.waypoints[name] = (
            float(pose[0]),
            float(pose[1]),
            float(pose[2]),
        )
        self.save()

    def delete(self, name: str) -> None:
        validate_waypoint_name(name)
        if name not in self.waypoints:
            raise ValueError(ERROR_NOT_FOUND)
        del self.waypoints[name]
        self.save()

    def get(self, name: str) -> PoseXYZ:
        validate_waypoint_name(name)
        if name not in self.waypoints:
            raise ValueError(ERROR_NOT_FOUND)
        return self.waypoints[name]

    def list_names(self) -> List[str]:
        return sorted(self.waypoints.keys())

    def assert_current_map(
        self,
        map_id: str,
        map_hash: str,
    ) -> None:
        if self.map_id is None or self.map_hash is None:
            raise ValueError(ERROR_NO_MAP)
        if self.map_id != map_id or self.map_hash != map_hash:
            raise ValueError(ERROR_MAP_MISMATCH)
