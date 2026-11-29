"""Configuration for P6 web manual control, read once at startup."""
from dataclasses import dataclass
import math
from pathlib import Path

import yaml

from .manual_config import _UniqueLoader, _read_regular



@dataclass(frozen=True)
class P6ManualSettings:
    version: int
    renewal_interval_ms: int
    input_timeout_ms: int
    feedback_timeout_s: float
    disconnect_timeout_ms: int
    stop_timeout_s: float
    web_port: int
    owner_state_dir: str

    def __post_init__(self):
        if type(self.version) is not int or self.version != 2:
            raise ValueError('unsupported P6 manual configuration version')
        if type(self.input_timeout_ms) is not int or not 1 <= self.input_timeout_ms <= 65535:
            raise ValueError('input_timeout_ms must fit a positive uint16')
        if (type(self.feedback_timeout_s) not in (float, int)
                or not math.isfinite(self.feedback_timeout_s)
                or self.feedback_timeout_s < 1e-9):
            raise ValueError('feedback_timeout_s must be finite and at least one nanosecond')
        if (type(self.renewal_interval_ms) is not int
                or type(self.disconnect_timeout_ms) is not int
                or not 0 < self.renewal_interval_ms < min(self.disconnect_timeout_ms, self.input_timeout_ms)
                or self.disconnect_timeout_ms > 60000):
            raise ValueError('invalid renewal or disconnect timeout')
        if (type(self.stop_timeout_s) not in (int, float)
                or not math.isfinite(self.stop_timeout_s)
                or not 0 < self.stop_timeout_s <= 60):
            raise ValueError('invalid STOP timeout')
        if type(self.web_port) is not int or not 0 <= self.web_port <= 65535:
            raise ValueError('invalid web port')
        if (not isinstance(self.owner_state_dir, str)
                or (self.owner_state_dir and not Path(self.owner_state_dir).is_absolute())
                or '\x00' in self.owner_state_dir):
            raise ValueError('owner_state_dir must be empty or an absolute path')


def _parse(data):
    try:
        text = data.decode('utf-8')
        if any(isinstance(event, yaml.AliasEvent) for event in yaml.parse(text)):
            raise ValueError('configuration aliases are not supported')
        values = yaml.load(text, Loader=_UniqueLoader)
        if isinstance(values, dict):
            missing = P6ManualSettings.__dataclass_fields__.keys() - values.keys()
            if missing:
                raise ValueError('P6 配置缺少字段：' + ', '.join(sorted(missing)))
        if not isinstance(values, dict) or set(values) != set(P6ManualSettings.__dataclass_fields__):
            raise ValueError('P6 manual configuration keys do not match the schema')
        return P6ManualSettings(**values)
    except (UnicodeDecodeError, yaml.YAMLError, TypeError) as error:
        raise ValueError('invalid P6 manual configuration') from error


class P6ManualConfigSession:
    def __init__(self, path):
        self.path = Path(path)
        self.applied = _parse(_read_regular(self.path)[0])
        self._closed = False

    def close(self, *, normal_exit, stop_confirmed):
        if self._closed:
            raise RuntimeError('manual configuration session already closed')
        self._closed = True
        return False


def open_p6_user_config(path):
    try:
        return P6ManualConfigSession(path)
    except FileNotFoundError as error:
        raise ValueError('没有与P6协议适配的网页端的配置文件manual_p6.yaml') from error
