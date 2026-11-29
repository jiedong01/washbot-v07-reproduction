"""Unit tests for waypoint YAML store and map binding."""

from pathlib import Path

import pytest

from washbot_decision.waypoint_store import (
    ERROR_MAP_MISMATCH,
    ERROR_NAME_EXISTS,
    ERROR_NO_LOCALIZATION,  # noqa: F401 - imported for completeness
    ERROR_NOT_FOUND,
    WaypointStore,
)


def test_save_load_overwrite(tmp_path: Path):
    store = WaypointStore(tmp_path)
    store.bind_empty('washbay_001', 'abc123', 1)
    store.upsert('HOME', (1.0, 2.0, 0.5), allow_overwrite=False)
    store.upsert('A', (3.0, 4.0, 0.0), allow_overwrite=False)
    assert store.list_names() == ['A', 'HOME']

    again = WaypointStore(tmp_path)
    again.load_for_map('washbay_001', 'abc123', 1)
    assert again.get('HOME') == (1.0, 2.0, 0.5)

    with pytest.raises(ValueError) as exc:
        again.upsert('HOME', (0.0, 0.0, 0.0), allow_overwrite=False)
    assert str(exc.value) == ERROR_NAME_EXISTS
    again.upsert('HOME', (9.0, 8.0, 1.0), allow_overwrite=True)
    assert again.get('HOME')[0] == 9.0


def test_map_hash_mismatch(tmp_path: Path):
    store = WaypointStore(tmp_path)
    store.bind_empty('washbay_001', 'hash_a', 1)
    store.upsert('HOME', (1.0, 0.0, 0.0), allow_overwrite=True)

    other = WaypointStore(tmp_path)
    with pytest.raises(ValueError) as exc:
        other.load_for_map('washbay_001', 'hash_b', 2)
    assert str(exc.value) == ERROR_MAP_MISMATCH


def test_assert_current_map(tmp_path: Path):
    store = WaypointStore(tmp_path)
    store.bind_empty('washbay_001', 'hash_a', 1)
    store.upsert('HOME', (0.0, 0.0, 0.0), allow_overwrite=True)
    with pytest.raises(ValueError) as exc:
        store.assert_current_map('washbay_001', 'other')
    assert str(exc.value) == ERROR_MAP_MISMATCH


def test_delete(tmp_path: Path):
    store = WaypointStore(tmp_path)
    store.bind_empty('m1', 'h1', 1)
    store.upsert('A', (1.0, 1.0, 0.0), allow_overwrite=True)
    store.delete('A')
    with pytest.raises(ValueError) as exc:
        store.get('A')
    assert str(exc.value) == ERROR_NOT_FOUND
