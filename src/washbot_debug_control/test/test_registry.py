import json
from washbot_debug_control.cli import main


def test_list_only_product_workflows(root,capsys):
    assert main(['--workspace',str(root),'list'])==0
    rows=json.loads(capsys.readouterr().out)
    assert [r['feature'] for r in rows]==['auto','manual','camera','rtab','logs','dual_bay']
    assert all(set(r)=={'feature','label'} for r in rows)


def test_minimal_verifier_uses_current_registry_contract(root, monkeypatch):
    import importlib.util
    import sys
    import types

    spec = importlib.util.spec_from_file_location(
        'minimal_verify_under_test', root / 'tools/debug_control_plane_baseline/minimal_verify.py')
    verifier = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(verifier)
    monkeypatch.setattr(verifier, 'ROOT', root)
    monkeypatch.setattr(verifier, 'verify_entry', lambda _root: {'status': 'PASS'})
    monkeypatch.setattr(verifier, 'historical_bash_audit', lambda _root: {'status': 'SEPARATE'})
    monkeypatch.setitem(sys.modules, 'verify_field_delta', types.SimpleNamespace(
        verify=lambda *_args, **_kwargs: {
            'status': 'NO_UNAUTHORIZED_CHANGE', 'reviewed_field_differences': {}}))
    report = verifier.verify(field_integrity=True)
    assert report['workflow_count'] == 6
    assert report['syntax'] == 'PASS'


def test_minimal_verifier_rejects_wrong_six_workflows(root, monkeypatch):
    import importlib.util
    import sys
    import types
    import pytest

    spec = importlib.util.spec_from_file_location(
        'minimal_verify_wrong_registry', root / 'tools/debug_control_plane_baseline/minimal_verify.py')
    verifier = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(verifier)
    monkeypatch.setattr(verifier, 'ROOT', root)
    monkeypatch.setattr(verifier, 'verify_entry', lambda _root: {'status': 'PASS'})
    monkeypatch.setattr(verifier, 'historical_bash_audit', lambda _root: {'status': 'SEPARATE'})
    monkeypatch.setitem(sys.modules, 'verify_field_delta', types.SimpleNamespace(
        verify=lambda *_args, **_kwargs: {
            'status': 'NO_UNAUTHORIZED_CHANGE', 'reviewed_field_differences': {}}))
    wrong = types.SimpleNamespace(modes=dict.fromkeys(('auto', 'manual', 'camera', 'rtab', 'logs', 'unexpected')))
    monkeypatch.setattr(verifier.Registry, 'load', lambda _root: wrong)
    with pytest.raises(AssertionError):
        verifier.verify(field_integrity=True)
