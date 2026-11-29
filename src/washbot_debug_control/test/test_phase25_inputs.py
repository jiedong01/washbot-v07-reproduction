import json
import pytest
from washbot_debug_control.inputs import InputSpec, InputType, InputResolver, UserGate, cli_values
from washbot_debug_control.cli import main


@pytest.mark.parametrize('kind,value,expected', [('INTEGER', '12', 12), ('FLOAT', '0.2', .2), ('BOOLEAN', 'no', False), ('STRING', 'a b', 'a b'), ('ARGUMENTS', '["a b", "--flag"]', ['a b', '--flag'])])
def test_typed_sources_share_resolution(kind, value, expected):
    resolver = InputResolver([InputSpec('value', InputType(kind))])
    assert resolver.resolve({'value': value}).plain()['value'] == expected
    assert resolver.resolve(prompt=lambda spec: value).plain()['value'] == expected
    assert resolver.resolve(cli_values(['value='+value])).plain()['value'] == expected


@pytest.mark.parametrize('kind,value', [('FLOAT', 'nan'), ('FLOAT', 'inf'), ('INTEGER', '1.2'), ('INTEGER', True), ('BOOLEAN', 'perhaps'), ('ARGUMENTS', '{"bad":1}')])
def test_invalid_typed_inputs_rejected(kind, value):
    with pytest.raises((ValueError, TypeError)):
        InputResolver([InputSpec('value', InputType(kind))]).resolve({'value': value})


def test_start_is_not_boolean_or_default():
    resolver = InputResolver([InputSpec('start', InputType.START_GATE, default='START')])
    with pytest.raises(ValueError):
        resolver.resolve({})
    for value in [True, 'true', ' START ', 'start']:
        with pytest.raises(ValueError):
            resolver.resolve({'start': value})
        assert not UserGate().accept(value)
    assert UserGate().accept('START')
    assert UserGate().accept(None, dry_run=True)


def test_paths_choices_bounds_and_duplicate_keys(tmp_path):
    file = tmp_path/'artifact'; file.write_text('evidence')
    spec = InputSpec('file', InputType.FILE, must_exist=True)
    assert InputResolver([spec]).resolve({'file': str(file)}).plain()['file'] == str(file)
    with pytest.raises(ValueError):
        InputResolver([spec]).resolve({'file': str(tmp_path/'missing')})
    with pytest.raises(ValueError):
        InputResolver([InputSpec('port', InputType.INTEGER, minimum=1, maximum=65535)]).resolve({'port': 65536})
    with pytest.raises(ValueError):
        cli_values(['wheel-stops=a', 'wheel_stops=b'])
    with pytest.raises(ValueError):
        InputResolver([]).resolve({'unexpected': True})
