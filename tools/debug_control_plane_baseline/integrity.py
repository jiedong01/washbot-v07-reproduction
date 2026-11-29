"""Read-only inventory of the final Bash dispatch, not execution of Bash.

Function extents use the next top-level definition as a conservative boundary.
Potential references are evidence, not a claim of a complete Bash AST/call graph.
The final dispatcher has one-line arms; unsupported syntax fails extraction.
"""
import hashlib
import re
import subprocess
from collections import Counter
from copy import deepcopy
from functools import lru_cache

BASE_COMMIT = "4b88a768d4c1714c5b07d55e5388e8d8b9837f32"
BASE_DEBUG_SHA256 = "dc07a6ed234f3e41d46710cfb504b67cbafd8811fc20029b82a92eb3cf53b854"
FIELD_COMMIT = "3a5412e5dfccd60c6d14c46f231b16c74c04c3cc"
FIELD_DEBUG_SHA256 = "85be7ba58a42d03adc2b83efa45d015936e3d53562d403da560491b9c5197716"
FUNCTION = re.compile(r"^([A-Za-z_]\w*)\(\)\s*([({])", re.M)


def matches_frozen_bytes(data, expected, pointer=None):
    if hashlib.sha256(data).hexdigest() == expected:
        return True
    # Accept a smudged LFS object only when BOTH the immutable pointer blob
    # matches the unchanged freeze digest and the object matches its oid/size.
    if pointer is None or hashlib.sha256(pointer).hexdigest() != expected:
        return False
    match = re.fullmatch(rb'version https://git-lfs.github.com/spec/v1\noid sha256:([0-9a-f]{64})\nsize ([0-9]+)\n', pointer)
    return bool(match and len(data) == int(match[2]) and hashlib.sha256(data).hexdigest() == match[1].decode())


def frozen_changes(root, files):
    changed = []
    for name, expected in files.items():
        path = root / name
        if not path.is_file():
            changed.append(name)
            continue
        data = path.read_bytes()
        if matches_frozen_bytes(data, expected):
            continue
        result = subprocess.run(['git', '-C', str(root), 'show', BASE_COMMIT + ':' + name],
                                capture_output=True, timeout=10)
        if result.returncode or not matches_frozen_bytes(data, expected, result.stdout):
            changed.append(name)
    return changed


def inspect_shell(source: bytes):
    # Repeated plans read identical frozen bytes. Keep the cache bounded and
    # return independent records; changed bytes always force a fresh parse.
    return deepcopy(_inspect_shell_cached(source))


@lru_cache(maxsize=2)
def _inspect_shell_cached(source: bytes):
    text = source.decode("utf-8")
    matches = list(FUNCTION.finditer(text))
    records = []
    effective = {}
    for index, match in enumerate(matches):
        end = matches[index + 1].start() if index + 1 < len(matches) else len(text)
        record = {"name": match[1], "line": text.count("\n", 0, match.start()) + 1,
                  "definition_index": index, "boundary": "next_top_level_definition",
                  "body": text[match.start():end]}
        records.append(record)
        effective[match[1]] = record
    for record in records:
        record["effective"] = effective[record["name"]] is record
        record["potential_references"] = sorted(set(re.findall(r"\b[A-Za-z_]\w*\b", record["body"])) & set(effective) - {record["name"]})
    dispatcher = effective["run_choice"]
    modes = []
    for offset, line in enumerate(dispatcher["body"].splitlines()):
        arm = re.fullmatch(r"\s*([0-9]+(?:\.[0-9]+)?(?:-legacy)?)\)\s*(.*?)\s*;;\s*", line)
        if not arm:
            continue
        mode, invocation = arm.groups()
        words = invocation.split()
        handler_index = 1 if words[0] == "run_with_workflow_lock" else 0
        handler = words[handler_index]
        if handler not in effective:
            raise ValueError(f"Unknown final handler: {mode} {handler}")
        modes.append({"mode": mode, "reachable": True, "handler": handler,
                      "invocation": invocation, "dispatch_line": dispatcher["line"] + offset,
                      "workflow_lock": handler_index == 1,
                      "arguments": words[handler_index + 1:]})
    if len(modes) != 97 or len({m["mode"] for m in modes}) != 97:
        raise ValueError("Final dispatch changed: inventory requires manual review")
    counts = Counter(r["name"] for r in records)
    return {"sha256": hashlib.sha256(source).hexdigest(), "line_count": len(text.splitlines()),
            "definitions": records, "effective": effective, "modes": modes,
            "duplicates": {k: v for k, v in counts.items() if v > 1}}


def historical_shell(root, *, field=False):
    """Read historical Bash only from a pinned Git object, never the live entry."""
    commit, expected = (FIELD_COMMIT, FIELD_DEBUG_SHA256) if field else (BASE_COMMIT, BASE_DEBUG_SHA256)
    result = subprocess.run(['git', '-C', str(root), 'show', commit+':debug.sh'],
                            capture_output=True, timeout=10, check=True)
    if hashlib.sha256(result.stdout).hexdigest() != expected:
        raise ValueError('Frozen audit object hash mismatch')
    return result.stdout


def historical_bash_audit(root):
    result = {}
    for name, field, commit in [('cloud', False, BASE_COMMIT), ('field', True, FIELD_COMMIT)]:
        data = historical_shell(root, field=field)
        result[name] = {'commit': commit, 'sha256': hashlib.sha256(data).hexdigest(),
                        'lines': len(data.splitlines()), 'source': 'FIXED_GIT_OBJECT'}
    if b'debug_photo_capture()' not in historical_shell(root, field=True):
        raise ValueError('Historical field photo entry evidence missing')
    return {'status': 'PASS', 'scripts': result, 'executed': False}


def frozen_audit(root):
    """MIGRATION_AUDIT_SOURCE: fixed Git object, never installed runtime config."""
    return inspect_shell(historical_shell(root))


def function_body(root, name):
    return frozen_audit(root)["effective"][name]["body"]
