"""Unadapted legacy actuator entry points must fail before touching ROS/UDP."""
from contextlib import nullcontext
import pytest

import washbot_debug_control.manual as manual
import washbot_debug_control.dual_bay as dual_bay
from washbot_debug_control.model import ControlError
from washbot_debug_control.workflows import execute


def forbidden(*_args, **_kwargs):
    pytest.fail('legacy actuator path was reached')


def test_old_keyboard_and_old_driver_are_not_live_control_paths(monkeypatch):
    monkeypatch.setattr(manual, 'control_lock', lambda _name: nullcontext())
    monkeypatch.setattr(manual, '_ensure_driver', forbidden)
    monkeypatch.setattr(manual, 'driver', forbidden)
    with pytest.raises(ControlError, match='P6'):
        manual.ensure_driver(None, None)
    with pytest.raises(ControlError, match='P6'):
        manual.open_keyboard(None)


def test_unadapted_dual_bay_physical_start_is_rejected(monkeypatch):
    monkeypatch.setattr(dual_bay, 'run_dual_bay', forbidden)
    class Registry:
        modes = {'dual_bay': {}}
        def resolve(self, name):
            return {'runner': 'dual_bay'}
    with pytest.raises(ControlError, match='P6'):
        execute(None, Registry(), 'dual_bay', {'action': 'start'})


def test_auto_start_rejected_before_runner(monkeypatch):
    from washbot_debug_control import auto
    monkeypatch.setattr(auto, 'run_auto', forbidden)

    class Registry:
        modes = {'auto': {}}
        def resolve(self, name):
            return {'runner': name}

    with pytest.raises(ControlError, match='P6'):
        execute(None, Registry(), 'auto', {'action': 'start'})


def test_rtab_start_uses_the_p6_mapping_workflow(monkeypatch):
    from washbot_debug_control import rtab
    calls = []
    monkeypatch.setattr(rtab, 'run_mapping', lambda store, registry, *, choose: calls.append(store))

    class Registry:
        modes = {'rtab': {}}
        def resolve(self, name):
            return {'runner': name}

    store = object()
    execute(store, Registry(), 'rtab', {'action': 'start'})
    assert calls == [store]
