import hashlib
from washbot_debug_control.artifacts.manager import inspect_binding
from washbot_debug_control.model import CheckStatus


def test_explicit_cross_session_rejected_and_missing_manifest_warns(tmp_path):
    paths, manifests = [], []
    for name, session in [('map.posegraph', 'a'), ('wheel.yaml', 'b')]:
        path = tmp_path/name
        path.write_text('data', encoding='utf-8')
        paths.append(path)
        manifests.append({'path': str(path), 'session_id': session, 'source_session_id': session,
                          'sha256': hashlib.sha256(path.read_bytes()).hexdigest(), 'valid': True})
    result = inspect_binding(paths, manifests)
    assert result.status == CheckStatus.FAIL and 'CROSS_SESSION_ARTIFACTS' in result.reason
    result = inspect_binding(paths)
    assert result.status == CheckStatus.WARN and 'LEGACY_UNVERIFIED' in result.reason


def test_same_export_session_does_not_prove_same_acquisition(tmp_path):
    path = tmp_path/'map.posegraph'
    path.write_text('map')
    item = {'path': str(path), 'session_id': 'export', 'valid': True, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
    assert inspect_binding([path], [item]).status == CheckStatus.WARN
