"""Menu integration uses only in-memory doubles; it never launches a driver."""
from contextlib import nullcontext
from types import SimpleNamespace
import sys

import pytest
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.workflows import manual_drive


@pytest.mark.parametrize('reason,expected', [
    ('terminal_requested_exit', 'COMPLETED'),
    ('lease_timeout', 'SAFETY_NOT_READY'),
])
def test_manual_menu_owns_web_session_and_stops_before_cleanup(registry, tmp_path, monkeypatch,
                                                                 reason, expected):
    import washbot_debug_control.manual as manual
    import washbot_debug_control.manual_p6_web_entry as entry
    import washbot_debug_control.manual_p6_driver as driver
    from washbot_debug_control.manual_p6_config import P6ManualConfigSession
    import yaml
    import washbot_debug_control.manual_web_workflow as workflow
    events = []
    class WebControl:
        last_result = None
        def initialize(self): events.append('initialize')
        def ready(self): return True
        def stop(self, timeout_s): events.append('stop'); return True
        def run(self, *, event_sink, diagnostics, observe_owner):
            events.append('web')
            return {'outcome': 'stopped', 'reason': reason, 'events': [],
                    'configuration': 'unchanged', 'earlier_events_dropped': 0}
    settings = yaml.safe_load((registry.root/'config/field/manual_p6.yaml').read_text())
    settings['owner_state_dir'] = ''
    config_path = tmp_path/'manual_p6.yaml'
    config_path.write_text(yaml.safe_dump(settings))
    config = P6ManualConfigSession(config_path)
    monkeypatch.setattr(sys, 'stdin', SimpleNamespace(isatty=lambda: True))
    monkeypatch.setattr(manual, 'control_lock', lambda _: nullcontext())
    monkeypatch.setattr(driver, 'ensure_p6_driver', lambda *_: events.append('ensure_driver'))
    monkeypatch.setattr(manual, 'open_keyboard', lambda *_: pytest.fail('legacy keyboard path used'))
    monkeypatch.setattr(workflow, 'terminal_input', lambda: nullcontext(object()))
    monkeypatch.setattr(entry, 'open_p6_manual_config', lambda _: config)
    monkeypatch.setattr(entry, 'open_p6_web_control', lambda *_: (WebControl(), {}))
    monkeypatch.setattr(entry, 'close_web_control', lambda _: events.append('close'))
    result = manual_drive(SessionStore(tmp_path/'sessions'), registry)
    assert result.result == expected
    import json
    effective = json.loads((tmp_path/'sessions'/result.session_id/'effective_config.json').read_text())
    assert effective['configuration']['manual_settings']['input_timeout_ms'] == settings['input_timeout_ms']
    assert effective['configuration']['manual_settings']['disconnect_timeout_ms'] == settings['disconnect_timeout_ms']
    assert events[:3] == ['ensure_driver', 'initialize', 'web']
    assert events[-1] == 'close'
    if reason == 'lease_timeout':
        assert events.index('stop') < events.index('close')
