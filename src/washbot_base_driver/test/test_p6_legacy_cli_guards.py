"""CLI behavior: legacy dangerous branches must return before dispatch.

Every dangerous function is replaced by an in-memory sentinel; no hardware or
network calls are made by these checks. Run against source or installed tools.
"""
import importlib.machinery
import importlib.util
from pathlib import Path
import sys

base = Path(sys.argv[1])
failures = []
class UnsafeBranch(BaseException): pass
def unsafe(name):
    def called(*_a, **_kw):
        raise UnsafeBranch(name)
    return called
def load(filename):
    path = base / filename
    if not path.exists() and filename.endswith(".py"):
        path = base / filename[:-3]
    loader = importlib.machinery.SourceFileLoader("guard_test_" + filename.replace(".", "_"), str(path))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    module = importlib.util.module_from_spec(spec); sys.modules[loader.name] = module
    loader.exec_module(module)
    return module
def check(name, module, field, argv, uses_sysargv):
    setattr(module, field, unsafe(name))
    original = sys.argv
    try:
        if uses_sysargv:
            sys.argv = [name, *argv]
            result = module.main()
        else:
            result = module.main(argv)
    except UnsafeBranch:
        failures.append(name)
        return
    except SystemExit as exc:
        result = exc.code
    finally:
        sys.argv = original
    if not isinstance(result, int) or result == 0:
        failures.append(name + "_not_rejected")
    else:
        print("LEGACY_GUARD_PASS", name, "exit=", result)

check("fake_mcu", load("fake_mcu_protocol4.py"), "run",
      ["--transport", "udp", "--run-for", "0.01"], False)
check("loopback_observe", load("protocol5_loopback.py"), "run_observer",
      ["observe", "--duration", "3", "--output", "unused.json"], False)
check("network_proxy", load("protocol44_network_fault_proxy.py"), "run_proxy", [], False)
check("imu_slow", load("protocol5_imu_covariance_calibration.py"), "collect_samples_slow",
      ["--phase", "slow", "--output", "unused.json"], True)
check("spray_udp", load("protocol5_spray_check.py"), "passive_udp",
      ["--source", "udp", "--duration", "3"], True)
if failures:
    raise AssertionError("legacy unsafe dispatch reached or not rejected: " + repr(failures))
print("LEGACY_GUARD_BEHAVIOR_PASS")
