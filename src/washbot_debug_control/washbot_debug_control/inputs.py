"""One input boundary for CLI, prompts and programmatic static plans."""
from dataclasses import asdict, dataclass, field
from enum import Enum
import math
import json
from pathlib import Path


class InputType(str, Enum):
    STRING = 'STRING'
    INTEGER = 'INTEGER'
    FLOAT = 'FLOAT'
    BOOLEAN = 'BOOLEAN'
    CHOICE = 'CHOICE'
    FILE = 'FILE'
    DIRECTORY = 'DIRECTORY'
    DEVICE = 'DEVICE'
    CONFIRMATION = 'CONFIRMATION'
    START_GATE = 'START_GATE'
    ARTIFACT_REFERENCE = 'ARTIFACT_REFERENCE'
    ARGUMENTS = 'ARGUMENTS'


@dataclass(frozen=True)
class InputSpec:
    name: str
    type: InputType
    required: bool = True
    default: object = None
    choices: tuple = ()
    minimum: float | None = None
    maximum: float | None = None
    source: str = ''
    must_exist: bool = False

    @classmethod
    def from_dict(cls, value):
        value = dict(value)
        value['type'] = InputType(value['type'])
        value['choices'] = tuple(value.get('choices', ()))
        return cls(**value)


@dataclass(frozen=True)
class UserGate:
    gate_type: str = 'START'
    required_for_execution: bool = True
    bypassable_in_dry_run: bool = True
    bypassable_in_real_execution: bool = False

    def accept(self, value, *, dry_run=False):
        return dry_run or (type(value) is str and value == self.gate_type)


@dataclass(frozen=True)
class ResolvedInput:
    name: str
    value: object
    source: str


@dataclass
class ResolvedInputs:
    values: dict = field(default_factory=dict)
    missing: list = field(default_factory=list)

    def plain(self):
        return {name: item.value for name, item in self.values.items()}

    def to_dict(self):
        return asdict(self)


def parse_value(spec, value, *, check_paths=True):
    kind = spec.type
    if kind == InputType.ARGUMENTS:
        value = json.loads(value) if isinstance(value, str) else value
        if not isinstance(value, list) or any(not isinstance(v, str) or '\x00' in v for v in value):
            raise ValueError(f'{spec.name}: JSON list of argument strings required')
        return value
    if kind in {InputType.START_GATE, InputType.CONFIRMATION}:
        expected = 'START' if kind == InputType.START_GATE else spec.default
        if type(value) is not str or value != expected:
            raise ValueError(f'{spec.name}: exact confirmation {expected!r} required')
    elif kind == InputType.BOOLEAN:
        if type(value) is bool:
            return value
        if type(value) is not str or value.lower() not in {'true', 'false', 'yes', 'no', '1', '0'}:
            raise ValueError(f'{spec.name}: invalid boolean')
        return value.lower() in {'true', 'yes', '1'}
    elif kind in {InputType.INTEGER, InputType.FLOAT}:
        if isinstance(value, bool):
            raise ValueError(f'{spec.name}: boolean is not a number')
        if kind == InputType.INTEGER:
            if str(value).strip().lstrip('+-').isdigit() is False:
                raise ValueError(f'{spec.name}: integer required')
            value = int(value)
        else:
            value = float(value)
        if not math.isfinite(value) or (spec.minimum is not None and value < spec.minimum) or (spec.maximum is not None and value > spec.maximum):
            raise ValueError(f'{spec.name}: outside source constraints')
        return value
    elif not isinstance(value, str) or '\x00' in value:
        raise ValueError(f'{spec.name}: string required')
    if kind == InputType.CHOICE and value not in spec.choices:
        raise ValueError(f'{spec.name}: expected one of {spec.choices}')
    if kind in {InputType.FILE, InputType.DIRECTORY, InputType.DEVICE} and spec.must_exist and check_paths:
        path = Path(value)
        valid = path.is_file() if kind == InputType.FILE else path.is_dir() if kind == InputType.DIRECTORY else path.exists()
        if not valid:
            raise ValueError(f'{spec.name}: required path unavailable')
    return value


class InputResolver:
    def __init__(self, specs):
        self.specs = [s if isinstance(s, InputSpec) else InputSpec.from_dict(s) for s in specs]
        if len({s.name for s in self.specs}) != len(self.specs):
            raise ValueError('Duplicate input names')

    def resolve(self, supplied=None, *, prompt=None, partial=False, check_paths=True):
        supplied = supplied or {}
        unknown = set(supplied) - {s.name for s in self.specs}
        if unknown:
            raise ValueError('Unknown inputs: ' + ', '.join(sorted(unknown)))
        result = ResolvedInputs()
        for spec in self.specs:
            source, value = 'programmatic/CLI', supplied.get(spec.name)
            gate = spec.type in {InputType.START_GATE, InputType.CONFIRMATION}
            if value is None and prompt is not None:
                value, source = prompt(spec), 'interactive'
            if value is None or value == '':
                value, source = (None if gate else spec.default), 'default'
            if value is None:
                if spec.required:
                    result.missing.append(spec.name)
                continue
            result.values[spec.name] = ResolvedInput(spec.name, parse_value(spec, value, check_paths=check_paths), source)
        if result.missing and not partial:
            raise ValueError('Missing inputs: ' + ', '.join(result.missing))
        return result


def cli_values(items):
    values = {}
    for item in items:
        key, sep, value = item.partition('=')
        key = key.replace('-', '_')
        if not sep or not key or key in values:
            raise ValueError('Inputs require unique NAME=VALUE')
        values[key] = value
    return values
