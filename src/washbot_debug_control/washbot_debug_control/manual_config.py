"""Validated manual settings are loaded once per driving session."""
from dataclasses import dataclass
import math
import os
from pathlib import Path
import stat
import tempfile

import yaml

from .manual_heading_inputs import ManualSettings


_EDITABLE = ('forward_mps', 'reverse_mps', 'turn_degrees_per_second', 'lead_degrees')
_FIELDS = {'version', *_EDITABLE, 'renewal_interval_ms', 'disconnect_timeout_ms', 'stop_timeout_s', 'web_port'}
_MAX_CONFIG_BYTES = 64 * 1024


class ConfigConflict(RuntimeError):
    """The configuration changed during this manual session."""


class _UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)
            if not isinstance(key, str) or key in result:
                raise ValueError('configuration has duplicate or invalid keys')
            result[key] = self.construct_object(value_node, deep=deep)
        return result


@dataclass(frozen=True)
class ManualConfig:
    version: int
    forward_mps: float
    reverse_mps: float
    turn_degrees_per_second: float
    lead_degrees: float
    renewal_interval_ms: int
    disconnect_timeout_ms: int
    stop_timeout_s: float
    web_port: int

    def __post_init__(self):
        if type(self.version) is not int or self.version != 1:
            raise ValueError('unsupported manual config version')
        if (type(self.renewal_interval_ms) is not int
                or type(self.disconnect_timeout_ms) is not int
                or not 0 < self.renewal_interval_ms < self.disconnect_timeout_ms <= 60000):
            raise ValueError('invalid manual renewal timing')
        if type(self.web_port) is not int or not 0 <= self.web_port <= 65535:
            raise ValueError('web_port must be 0 or a valid TCP port')
        values = (self.forward_mps, self.reverse_mps, self.turn_degrees_per_second,
                  self.lead_degrees, self.stop_timeout_s)
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
            raise ValueError('manual parameters must be finite numbers')
        ManualSettings(self.forward_mps, self.reverse_mps, self.turn_degrees_per_second,
                       self.lead_degrees, self.stop_timeout_s)


def _parse(data):
    try:
        text = data.decode('utf-8')
        if any(isinstance(event, yaml.AliasEvent) for event in yaml.parse(text)):
            raise ValueError('configuration aliases are not supported')
        values = yaml.load(text, Loader=_UniqueLoader)
    except (UnicodeDecodeError, yaml.YAMLError) as error:
        raise ValueError('invalid manual configuration') from error
    if not isinstance(values, dict) or set(values) != _FIELDS:
        raise ValueError('manual configuration keys do not match the schema')
    return text, ManualConfig(**values)


def _read_regular(path):
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC)
    try:
        before = os.fstat(fd)
        if not stat.S_ISREG(before.st_mode) or before.st_size > _MAX_CONFIG_BYTES:
            raise ValueError('manual configuration is not a small regular file')
        with os.fdopen(fd, 'rb', closefd=False) as stream:
            data = stream.read(_MAX_CONFIG_BYTES + 1)
        after = os.fstat(fd)
        if (len(data) > _MAX_CONFIG_BYTES or before.st_size != after.st_size
                or before.st_mtime_ns != after.st_mtime_ns):
            raise ConfigConflict('configuration changed while being read')
        return data, before
    finally:
        os.close(fd)


def _sync_directory(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


class ManualConfigSession:
    def __init__(self, path):
        self.path = Path(path)
        data, _ = _read_regular(self.path)
        _, self.applied = _parse(data)
        self._closed = False

    def close(self, *, normal_exit, stop_confirmed):
        if self._closed:
            raise RuntimeError('manual configuration session is closed')
        self._closed = True
        # The web session never modifies settings or rewrites the user's file.
        return False


def open_user_config(default_path, user_path):
    """Create a private runtime copy once; never replace an existing file."""
    default_path, user_path = Path(default_path), Path(user_path)
    user_path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    try:
        return ManualConfigSession(user_path)
    except FileNotFoundError:
        pass
    default_data, _ = _read_regular(default_path)
    _parse(default_data)
    fd, name = tempfile.mkstemp(prefix='.' + user_path.name + '.init-', dir=user_path.parent)
    temporary = Path(name)
    try:
        with os.fdopen(fd, 'wb') as stream:
            os.fchmod(stream.fileno(), 0o600)
            stream.write(default_data)
            stream.flush()
            os.fsync(stream.fileno())
        try:
            os.link(temporary, user_path, follow_symlinks=False)
            _sync_directory(user_path.parent)
        except FileExistsError:
            # A concurrent creator owns this path; inspect it, never overwrite.
            pass
    finally:
        temporary.unlink(missing_ok=True)
    return ManualConfigSession(user_path)
