"""Current product entry contract, independent of historical Bash evidence."""
import hashlib
from pathlib import Path

ENTRY = '''#!/usr/bin/env bash
set -euo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
exec bash "${workspace}/src/washbot_debug_control/scripts/debug-v2" "$@"
'''
LAUNCHER = 'src/washbot_debug_control/scripts/debug-v2'
LAUNCHER_SHA256 = 'd626b0978f31e2c1e5b6b1032f21d2d930052dbb033b4c2fe23629f89eb3411c'


def verify_entry(root):
    root = Path(root)
    expected = {'debug.sh': hashlib.sha256(ENTRY.encode()).hexdigest(), LAUNCHER: LAUNCHER_SHA256}
    observed = {}
    invalid = []
    for name, checksum in expected.items():
        path = root / name
        actual = hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() and not path.is_symlink() else 'MISSING_OR_SYMLINK'
        observed[name] = {'expected': checksum, 'actual': actual}
        if actual != checksum:
            invalid.append(name)
    return {'status': 'PASS' if not invalid else 'FAIL', 'files': observed,
            'invalid_files': invalid, 'install': 'install_v2', 'legacy_bash_dependency': False}
