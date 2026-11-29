"""Atomic manifests and deliberately narrow environment capture."""
import json
import os
import re
import tempfile
from pathlib import Path

SENSITIVE = re.compile(r"password|passwd|token|secret|authorization|credential|api[_-]?key", re.I)
ENV_KEYS = ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "ROS2_WS", "WASHBOT_DRY_RUN",
            "BASE_TRANSPORT", "BASE_MCU_IP", "BASE_MCU_PORT", "BASE_LOCAL_PORT",
            "C1_SERIAL_PORT", "WASHBOT_SEMANTIC_REAL")


def redact(value):
    if isinstance(value, dict):
        return {str(k): v if str(k) == 'motion_authorization' and isinstance(v, str) and v in {
                    'NOT_GRANTED', 'DENIED', 'NOT_OBSERVED', 'OBSERVED_ALLOWED'}
                else "[REDACTED]" if SENSITIVE.search(str(k)) else redact(v)
                for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        result, hide_next = [], False
        for item in value:
            result.append("[REDACTED]" if hide_next else redact(item))
            hide_next = isinstance(item, str) and item.startswith("-") and bool(SENSITIVE.search(item)) and "=" not in item
        return result
    if isinstance(value, str):
        value = re.sub(r"(https?://)[^/@\s]+:[^/@\s]+@", r"\1[REDACTED]@", value)
        value = re.sub(r"(?i)(bearer\s+)\S+", r"\1[REDACTED]", value)
        value = re.sub(r"(?i)((?:password|token|secret|api[_-]?key)\s*[:=]\s*)[^\s,;]+", r"\1[REDACTED]", value)
    return value


def atomic_json(path: Path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=".manifest-", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as stream:
            json.dump(redact(data), stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def captured_environment(environment=None):
    environment = os.environ if environment is None else environment
    return redact({key: environment[key] for key in ENV_KEYS if key in environment})
