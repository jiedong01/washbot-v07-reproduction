"""Declarative offline workflows. No shell evaluation, subprocess or ROS imports."""
from copy import deepcopy
from dataclasses import asdict, dataclass
import re
from washbot_debug_control.inputs import InputResolver


@dataclass(frozen=True)
class ValidationResult:
    status: str
    exit_code: int | None
    reason: str
    evidence: dict
    raw_output: str = ''

    def __post_init__(self):
        if self.status not in {'PASS', 'FAIL', 'WARN', 'SKIP', 'ERROR'}:
            raise ValueError('Invalid validation status')

    @classmethod
    def parse(cls, exit_code, *, report=None, schema=None, raw_output=''):
        if exit_code is None:
            return cls('SKIP', None, 'Program was not executed', {}, raw_output)
        if schema is not None:
            if not isinstance(report, dict) or report.get('schema') != schema or report.get('result') not in {'PASS', 'FAIL'}:
                return cls('ERROR', exit_code, 'Missing/invalid structured report', {}, raw_output)
            status = 'PASS' if exit_code == 0 and report['result'] == 'PASS' else 'FAIL'
            return cls(status, exit_code, 'Structured checker result; no motion authorization', report, raw_output)
        return cls('PASS' if exit_code == 0 else 'FAIL', exit_code, 'Process exit status only', {}, raw_output)


def bind(value, inputs):
    """Typed substitution only. A whole placeholder retains its value type."""
    if isinstance(value, dict):
        return {k: bind(v, inputs) for k, v in value.items()}
    if isinstance(value, list):
        return [bind(v, inputs) for v in value]
    if isinstance(value, str):
        whole = re.fullmatch(r'\{input:([\w]+)\}', value)
        if whole:
            return inputs.get(whole[1], value)
        return re.sub(r'\{input:([\w]+)\}', lambda m: str(inputs.get(m[1], m[0])), value)
    return value


def compile_profile(profile, supplied=None, *, prompt=None, planner=None, environment=None, artifact_manifests=()):
    resolved = InputResolver(profile['inputs']).resolve(supplied, prompt=prompt, partial=True, check_paths=False)
    values = resolved.plain()
    artifact_bindings = {}
    from washbot_debug_control.artifacts.resolver import ArtifactResolver
    from pathlib import Path
    resolver = ArtifactResolver(artifact_manifests)
    kinds = {'map': 'map', 'wheel_stops': 'wheel_stops', 'static_json': 'calibration', 'slow_json': 'calibration', 'model': 'model'}
    for name, kind in kinds.items():
        if name not in values:
            continue
        raw = values[name]
        try:
            selection = {'latest': True} if raw == 'latest' else {'session': raw[8:]} if raw.startswith('session:') else {'path': raw}
            reference = resolver.resolve(kind, **selection)
            artifact_bindings[name] = reference.to_dict()
            values[name] = reference.path
        except ValueError as error:
            artifact_bindings[name] = {'selection': raw, 'provenance': 'UNRESOLVED', 'reason': str(error)}
    if 'posegraph' in values:
        prefix = values['posegraph']
        artifact_bindings['posegraph'] = {'path': prefix, 'provenance': 'LEGACY_UNVERIFIED',
            'required_pair': [prefix+'.posegraph', prefix+'.data'],
            'pair_present': all(Path(prefix+suffix).is_file() for suffix in ('.posegraph','.data')),
            'reason': 'Both file hashes and shared acquisition must be verified before runtime use'}
    for token in values.get('arguments', []):
        if profile.get('safety', {}).get('execution_enabled') is False and token in {'execution_enabled:=true', 'execution_enabled:=True', 'execution_enabled:=1'}:
            raise ValueError('This profile forbids enabling execution')
    if 'posegraph' in values and (not values['posegraph'] or values['posegraph'].endswith(('.posegraph', '.data'))):
        raise ValueError('posegraph must be a nonempty prefix without extension')
    if 'map_name' in values and not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9._-]*', values['map_name']):
        raise ValueError('Invalid map name')
    if values.get('phase') in {'slow', 'merge'} and not values.get('static_json'):
        resolved.missing.append('static_json')
    if values.get('phase') == 'merge' and not values.get('slow_json'):
        resolved.missing.append('slow_json')
    if values.get('apply_yaml') and values.get('apply_confirmation') != 'APPLY':
        resolved.missing.append('apply_confirmation')
    stages = deepcopy(profile['stages'])
    selection = profile.get('select')
    if selection:
        selected = values.get(selection['input'])
        if selected is not None:
            if selected not in selection['branches']:
                raise ValueError('Unsupported profile branch')
            stages += deepcopy(selection['branches'][selected])
        else:
            stages.append({'operation': 'select', 'input': selection['input'], 'branches': deepcopy(selection['branches'])})
    stages = bind(stages, values)
    for item in stages:
        if item['operation'] == 'require_input' and (item['name'] not in values or values[item['name']] in item.get('reject', [])):
            resolved.missing.append(item['name'])
    def resolve_sources(item):
        if isinstance(item, list):
            return [resolve_sources(v) for v in item]
        if not isinstance(item, dict):
            return item
        item = {k: resolve_sources(v) for k, v in item.items()}
        source = item.get('argv_source')
        if source and planner:
            from .bindings import command
            if source.get('resolver') == 'follow_arguments':
                args = planner.follow_arguments(source['mode'])
                args.update(item.get('bindings', {}))
                argv = ['ros2', 'launch', 'washbot_bringup', 'washbot_workbay_mapping.launch.py'] + [f'{k}:={str(v).lower() if isinstance(v, bool) else v}' for k, v in args.items()]
            else:
                bindings = source.get('bindings', {})
                argv, unresolved = command(planner.bindings, planner.registry.root,
                    source['handler'], source['array'], environment, bindings)
                item['unresolved_source_parameters'] = unresolved
                if unresolved:
                    item['source_resolution_status'] = 'DYNAMIC_RESOLUTION_REQUIRED'
            item['argv'] = argv
        if 'argv' in item:
            for addition in item.get('append_arguments', []):
                if all(values.get(k) == v for k, v in addition.get('when', {}).items()) and (not addition.get('provided') or values.get(addition['provided'])):
                    item['argv'] += addition['argv']
            item['argv'] = [str(part).lower() if isinstance(part, bool) else str(part) for arg in item['argv'] for part in (arg if isinstance(arg, list) else [arg])]
        return item
    stages = resolve_sources(stages)
    return {'runner': profile['archetype'], 'inputs': resolved.to_dict(),
            'stages': stages, 'cleanup': deepcopy(profile['cleanup']),
            'safety': deepcopy(profile['safety']), 'artifacts': deepcopy(profile['artifacts']),
            'runtime_status': profile['runtime_status'], 'runtime_enabled': False,
            'static_differences': profile.get('differences', []), 'evidence': profile['evidence'],
            'artifact_bindings': artifact_bindings,
            'mock_scope': 'Typed branches, operation order and failure/cleanup propagation. Named readiness, condition strings, delegation and ROS responses require explicit adapter observations; not semantically executed by ProfileRunner.'}
