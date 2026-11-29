import pytest

from washbot_debug_control.manual_web_entry import ManualWebControl


class Clock:
    now = 10.
    def __call__(self): return self.now


class Executor:
    def __init__(self, clock): self.clock = clock
    def spin_once(self, timeout_sec): self.clock.now += timeout_sec


class Terminal:
    def __init__(self, inputs=()): self.inputs = iter(inputs)
    def poll(self): return next(self.inputs, None)


class Bridge:
    failure = ''
    def __init__(self, ready_after=1):
        self.calls = 0
        self.ready_after = ready_after
        self.stop_calls = 0
    def initialize_step(self):
        self.calls += 1
        return self.calls >= self.ready_after
    def feedback(self): return object() if self.calls >= self.ready_after else None
    def stop_and_confirm(self, executor, timeout_s):
        self.stop_calls += 1
        return True


def test_initialization_waits_for_validated_bridge_and_reports_ready():
    clock = Clock(); bridge = Bridge(3)
    entry = ManualWebControl(bridge, Executor(clock), Terminal(), object(), clock=clock)
    entry.initialize(timeout_s=1.)
    assert bridge.calls == 3
    assert entry.ready()
    assert entry.stop(timeout_s=2.) and bridge.stop_calls == 1


def test_terminal_disconnect_during_startup_aborts_instead_of_opening_web():
    clock = Clock(); bridge = Bridge(100)
    entry = ManualWebControl(bridge, Executor(clock), Terminal(['closed']), object(), clock=clock)
    with pytest.raises(RuntimeError, match='终端'):
        entry.initialize(timeout_s=1.)
    assert not entry.ready()


def test_initialization_timeout_does_not_claim_readiness():
    clock = Clock(); bridge = Bridge(100)
    entry = ManualWebControl(bridge, Executor(clock), Terminal(), object(), clock=clock)
    with pytest.raises(RuntimeError, match='初始化'):
        entry.initialize(timeout_s=.05)
    assert not entry.ready()


def test_ros_callbacks_continue_while_menu_thread_is_busy():
    import threading
    from washbot_debug_control.manual_web_entry import BackgroundExecutor
    class FakeExecutor:
        def __init__(self): self.wake = threading.Event(); self.observed = threading.Event(); self.end = False
        def spin(self):
            while not self.end:
                if self.wake.wait(.1): self.wake.clear(); self.observed.set()
        def shutdown(self, timeout_sec): self.end = True; self.wake.set(); return True
    executor = FakeExecutor(); pump = BackgroundExecutor(executor)
    pump.start()
    try:
        executor.wake.set()
        assert executor.observed.wait(1.), 'ROS executor must progress without a menu-thread spin'
        pump.spin_once(timeout_sec=.001)
    finally:
        pump.shutdown()


def test_ros_executor_failure_is_reported_to_session():
    import threading
    from washbot_debug_control.manual_web_entry import BackgroundExecutor
    class BrokenExecutor:
        def spin(self): raise RuntimeError('callback failed')
        def shutdown(self, timeout_sec): return True
    pump = BackgroundExecutor(BrokenExecutor())
    pump.start()
    try:
        with pytest.raises(RuntimeError, match='ROS executor'):
            pump.spin_once(timeout_sec=.2)
    finally:
        pump.shutdown()


@pytest.fixture
def installed_manual_config(tmp_path, monkeypatch):
    """Reproduce the project's symlink-install without touching user settings."""
    import sys
    import types
    from pathlib import Path

    root = tmp_path / 'workspace'
    source = root / 'src/washbot_debug_control/config/manual_heading.yaml'
    source.parent.mkdir(parents=True)
    source.write_bytes((Path(__file__).resolve().parents[1] / 'config/manual_heading.yaml').read_bytes())
    prefix = root / 'install_v2/washbot_debug_control'
    default = prefix / 'share/washbot_debug_control/config/manual_heading.yaml'
    default.parent.mkdir(parents=True)
    default.symlink_to(source)
    packages = types.ModuleType('ament_index_python.packages')
    packages.get_package_prefix = lambda name: str(prefix) if name == 'washbot_debug_control' else None
    package = types.ModuleType('ament_index_python')
    package.__path__ = []
    monkeypatch.setitem(sys.modules, 'ament_index_python', package)
    monkeypatch.setitem(sys.modules, 'ament_index_python.packages', packages)
    config_home = tmp_path / 'config'
    monkeypatch.setenv('XDG_CONFIG_HOME', str(config_home))
    return root, source, default, config_home / 'washbot/manual_heading.yaml'


def test_user_config_initializes_from_verified_symlink_install(installed_manual_config):
    from washbot_debug_control.manual_web_entry import open_manual_config

    root, source, _default, user = installed_manual_config
    session = open_manual_config(root)
    assert session.applied.forward_mps == .05
    assert user.read_bytes() == source.read_bytes()
    changed = source.read_text().replace('forward_mps: 0.05', 'forward_mps: 0.11')
    user.write_text(changed)
    assert open_manual_config(root).applied.forward_mps == .11
    assert user.read_text() == changed


def test_user_config_rejects_mismatched_installed_default(installed_manual_config):
    from washbot_debug_control.manual_web_entry import open_manual_config

    root, source, default, user = installed_manual_config
    default.unlink()
    default.write_text(source.read_text().replace('forward_mps: 0.05', 'forward_mps: 0.11'))
    with pytest.raises(ValueError, match='默认配置与候选安装不一致'):
        open_manual_config(root)
    assert not user.exists()


def test_user_config_still_rejects_symlinked_user_file(installed_manual_config):
    from washbot_debug_control.manual_web_entry import open_manual_config

    root, source, _default, user = installed_manual_config
    user.parent.mkdir(parents=True)
    user.symlink_to(source)
    with pytest.raises(OSError):
        open_manual_config(root)
