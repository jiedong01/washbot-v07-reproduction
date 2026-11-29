import pytest
from washbot_debug_control.profiles.loader import Registry,workspace_root


def test_six_features_and_no_retired_registry(registry):
    assert tuple(registry.modes)==('auto','manual','camera','rtab','logs','dual_bay')
    assert len(registry.static_profiles)==4
    for name in ('1','22','35','40','43','49','50.3','90'):
        with pytest.raises(Exception):registry.resolve(name)


def test_explicit_workspace(root):assert workspace_root(root)==root


def test_wrong_schema_rejected(root):
    with pytest.raises(ValueError):Registry({'schema_version':1,'modes':[]},root)
