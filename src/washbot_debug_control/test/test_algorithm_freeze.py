import hashlib
import json
import pytest
from integrity import historical_bash_audit, frozen_changes
from entry_integrity import verify_entry




@pytest.mark.cloud_freeze
def test_frozen_surface_and_editor_unchanged(root):
    manifest = json.loads((root / "tools/debug_control_plane_baseline/frozen_surface_sha256.json").read_text(encoding="utf-8"))
    changed = frozen_changes(root, manifest['files'])
    assert changed == []
    assert verify_entry(root)['status'] == 'PASS'
    # Personal editor settings are intentionally absent from a clean CI checkout.
    editor = root / '.vscode/settings.json'
    if editor.exists():
        assert hashlib.sha256(editor.read_bytes()).hexdigest() == manifest["protected_editor_sha256"]


def test_historical_bash_and_current_entry_are_independent(root):
    report = historical_bash_audit(root)
    assert report['status'] == 'PASS' and report['executed'] is False
    assert report['scripts']['field']['lines'] == 11865
    assert verify_entry(root)['status'] == 'PASS'
