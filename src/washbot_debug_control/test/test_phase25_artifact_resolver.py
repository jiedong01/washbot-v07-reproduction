import hashlib
import pytest
from washbot_debug_control.artifacts.resolver import ArtifactResolver


def record(path, **kw):
    return dict(path=str(path), type='wheel_stops', valid=True, source_session_id='acquisition', session_id='export',
                frame_id='map', sha256=hashlib.sha256(path.read_bytes()).hexdigest(), created_at=kw.get('date', '2026-01-01'))


def test_explicit_legacy_does_not_invent_provenance(tmp_path):
    p=tmp_path/'wheel.yaml'; p.write_text('frame_id: map')
    value=ArtifactResolver().resolve('wheel_stops', path=p)
    assert value.provenance == 'LEGACY_UNVERIFIED' and value.source_session_id == 'UNKNOWN'
    with pytest.raises(ValueError):
        ArtifactResolver().resolve('wheel_stops', latest=True)


def test_latest_compatible_uses_evidence_not_mtime(tmp_path):
    a=tmp_path/'a'; b=tmp_path/'b'; a.write_text('a'); b.write_text('b')
    first, second=record(a, date='2026-02-01'), record(b, date='2026-01-01')
    resolver=ArtifactResolver([first, second])
    assert resolver.resolve('wheel_stops', latest=True, frame='map').path == str(a.resolve())
    first['frame_id']='odom'
    assert resolver.resolve('wheel_stops', latest=True, frame='map').path == str(b.resolve())
    with pytest.raises(ValueError):
        resolver.resolve('wheel_stops', path=a, frame='map')
    b.write_text('tampered')
    with pytest.raises(ValueError):
        resolver.resolve('wheel_stops', path=b)


def test_session_selection_requires_acquisition_and_disambiguation(tmp_path):
    p=tmp_path/'a'; p.write_text('a'); item=record(p)
    assert ArtifactResolver([item]).resolve('wheel_stops', session='export').source_session_id == 'acquisition'
    item['source_session_id']='UNKNOWN'
    with pytest.raises(ValueError):
        ArtifactResolver([item]).resolve('wheel_stops', session='export')


@pytest.mark.parametrize('item', [None, {}, {'type': 'map'}, {'type': 'map', 'path': ''},
    {'type': 'map', 'path': '/map', 'valid': 'true'},
    {'type': 'map', 'path': '/map', 'source_session_id': None}])
def test_malformed_manifest_is_a_configuration_error(item):
    with pytest.raises(ValueError):
        ArtifactResolver([item])
