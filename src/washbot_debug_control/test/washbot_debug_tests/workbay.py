"""Reviewed workbay execution, deliberately confined to an explicit test backend.

The static contract is the input to this runner, never RuntimeProgram. Existing
controller arguments and algorithms remain source-owned. Unsupported lifecycle
choices fail before spawning; no durable process handoff is claimed.
"""
from copy import deepcopy
import hashlib
import json
import os
from pathlib import Path
import sys

from washbot_debug_control.model import ControlError, FailureCode
from washbot_debug_control.session.manifest import now
from washbot_debug_control.session.signals import interruption_scope, shield_cleanup
from washbot_debug_control.session.state import State
from washbot_debug_control.storage import atomic_json
from washbot_debug_control.supervisor.process import Supervisor

MODES = ('48.1', '48.1-legacy', '48.2')
# Review seals cover ALL conditions, operations, cleanup and safety clauses of
# the three existing profiles. A changed/new clause requires an adapter review,
# never fall-through. These are not the algorithm/baseline freeze manifest.
REVIEWED = {
    '48.1': 'e83f5c5e070e43091dc0935a3061eaf2ede1fb0886da952d57fc2aaab7f6633d',
    '48.1-legacy': '116a81de365e15a7aaf274393e079cb047bd1b4676c711402cb77d8cc6486cf6',
    '48.2': '376a4bc0731fe5b565addfcf1fe0f2503828604e440ea91529555428c1716393',
}
NS = '/washbot_debug_test/workbay'
SCENARIOS = ('complete', 'readiness_reject', 'service_reject', 'service_timeout',
             'data_stop', 'status_stop', 'stale_header', 'session_mismatch', 'generation_mismatch',
             'process_exit', 'cancel', 'cancel_unconfirmed', 'cancel_nonzero', 'abort_reject')


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def reject(reason, code=FailureCode.CONFIG_ERROR):
    raise ControlError(code, reason)


def reviewed_develop_path(path,candidate,proof):
    """Accept exact colcon Python symlinks, never an arbitrary build underlay."""
    record=proof.get('python_develop_paths',{}).get(str(path),{})
    name=record.get('package')
    if name not in {'washbot_debug_control','washbot_bringup','washbot_api'}:return False
    root=candidate.parent
    if path!=root/'build_v2'/name:return False
    source=root/'src'/name/name
    module=path/name
    original=root/'src'/name/'package.xml'
    installed=candidate/name/'share'/name/'package.xml'
    return (module.is_symlink() and module.resolve()==source
        and record.get('source')==str(source)
        and original.is_file() and installed.is_file()
        and original.read_bytes()==installed.read_bytes())


class IsolatedBackend:
    """No production backend, arbitrary command injection or automatic fallback."""
    name = 'isolated_ros_fake'

    def __init__(self, *, scenario='complete', retention='scoped_cleanup'):
        if scenario not in SCENARIOS:
            reject('Unimplemented fault scenario: ' + scenario)
        if retention != 'scoped_cleanup':
            reject('NOT_IMPLEMENTED: durable retention/handoff; use explicit scoped_cleanup')
        self.scenario, self.retention = scenario, retention

    def validate(self):
        if (os.environ.get('WASHBOT_V2_ROS_TEST') != '1'
                or os.environ.get('ROS_DOMAIN_ID') != '187'
                or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
                or os.environ.get('FINAL_MOTION_CHAIN_READY', '0') != '0'):
            reject('Explicit isolated backend requires opt-in, domain 187, localhost-only and motion lock')
        for key in ('AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH'):
            for p in (Path(x) for x in os.environ.get(key, '').split(':') if x):
                if key == 'PYTHONPATH' and p.resolve() == Path(__file__).resolve().parent.parent:
                    continue  # Exact engineering-only source tree, never a ROS installation.
                if not p.is_relative_to('/home/sunrise/ros2_ws'):
                    continue
                candidate = Path('/home/sunrise/ros2_ws/install_v2')
                proof = candidate/'.washbot_v2_candidate.json'
                evidence=json.loads(proof.read_text()) if proof.is_file() else {}
                allowed=p.is_relative_to(candidate) or (
                    key=='PYTHONPATH' and reviewed_develop_path(p,candidate,evidence))
                if (os.environ.get('WASHBOT_V2_CANDIDATE_PREFIX') != str(candidate)
                        or not allowed or not proof.is_file()
                        or evidence.get('source_workspace') != '/home/sunrise/ros2_ws'):
                    reject('Production underlay forbidden: ' + key)

    def command(self, component, execution, contract_path):
        self.validate()
        if component == 'follow_bridge':
            source = execution['source_argv'][component]
            # Same module and original parameters; remap every absolute endpoint.
            argv = [sys.executable, '-m', 'washbot_decision.follow_debug_motion_bridge', *source[4:]]
            for name in ('/base/link_state', '/base/system_state', '/base/mode_command',
                         '/base/communication_rearm_ack', '/washbot/follow/allow_motion'):
                argv += ['-r', name + ':=' + NS + name]
            argv += ['-r', '__ns:=' + NS]
            return argv
        if component not in {'base_driver', 'workbay_mapping'}:
            reject('Unimplemented component adapter: ' + component)
        return [sys.executable, '-m', 'washbot_debug_tests.workbay_fake',
                '--component', component, '--contract', str(contract_path)]


def compile_execution(planner, plan, backend):
    if type(backend) is not IsolatedBackend:
        reject('Explicit reviewed IsolatedBackend required; production fallback forbidden')
    backend.validate()
    mode = plan.resolved_mode
    if mode not in MODES or plan.runtime_program is not None:
        reject('Only bound workbay static contracts are executable; RuntimeProgram forbidden')
    raw = planner.registry.static_profiles[mode]
    if digest(raw) != REVIEWED[mode]:
        reject('Unreviewed condition/operation/adapter or profile policy')
    contract = plan.static_contract
    if not contract or contract['inputs']['missing']:
        reject('Required typed inputs missing')
    values = {k: v['value'] for k, v in contract['inputs']['values'].items()}
    if values.get('serial') != '/dev/washbot_debug_fake':
        reject('Isolation requires explicit serial=/dev/washbot_debug_fake; no device discovery/open')
    # Re-resolve from the reviewed profile and typed values. Tampered conditions,
    # argv, service endpoints or cleanup instructions are rejected as a whole.
    from washbot_debug_tests.static_profiles import compile_profile
    expected = compile_profile(raw, values, planner=planner, environment={})
    actual = deepcopy(contract)
    for key in expected['inputs']['values']:
        actual['inputs']['values'][key]['source'] = expected['inputs']['values'][key]['source']
    if actual != expected:
        reject('Static contract differs from reviewed typed execution relation')
    source_argv = {s['component']: s['argv'] for s in contract['stages'] if s['operation'] == 'start_component'}
    for argv in source_argv.values():
        if any('${' in a or '{input:' in a or 'USER_INPUT' in a for a in argv):
            reject('Unresolved argv binding')
    return {'schema': 'washbot.workbay.execution.v1', 'mode': mode,
            'backend': backend.name, 'namespace': NS, 'domain_id': 187,
            'scenario': backend.scenario, 'retention': backend.retention,
            'profile_sha256': REVIEWED[mode], 'contract_sha256': digest(contract),
            'inputs': values, 'source_argv': source_argv,
            'stages': deepcopy(contract['stages']),
            'isolation_adaptations': {
                'environment': 'domain187 localhost1; never source production',
                'ensure_base': 'fake typed Protocol5 peer; no driver/device/persistent write',
                'replace_owned': 'fresh session; external replacement refused',
                'resolve_device': 'explicit fake sentinel only; no serial access',
                'readiness': 'typed protocol plus profile-specific ROS readiness after stack start',
                'workbay_mapping': 'fake controller endpoints carrying original launch argv',
                'follow_bridge': 'unchanged real bridge, all five endpoints remapped',
                'program': 'same lifecycle/action/owner checks via scoped ROS adapter',
                'user_gate': 'exact START; cancellation or missing confirmation rejects',
                'service': 'same Trigger request and success field, reserved namespace',
                'monitor': 'original status schema and AbortConfirmation; bounded no TTY',
                'cleanup': 'stop all newly owned test children; external identities untouched',
                'retention': 'explicit finite test scope; durable handoff NOT_IMPLEMENTED'},
            'hardware_acceptance': 'NOT_TESTED'}


class WorkbayRunner:
    def __init__(self, store):
        self.store = store
        self.supervisor = None

    def execute(self, planner, plan, *, backend, confirm=None, cancel=None, external=None):
        profile = planner.registry.resolve(plan.resolved_mode)
        session = self.store.create(plan, profile, planner.registry.root,
                                    {'static_contract': plan.static_contract})
        directory = self.store.directory / session.session_id
        supervisor = self.supervisor = Supervisor(session.session_id, directory)
        trace, execution = [], None
        ros = None
        active = False
        cleanup_errors = []

        def record(step, **details):
            trace.append({'step': step, 'at': now(), **details})
            session.processes = supervisor.manifest()
            atomic_json(directory / 'execution_trace.json', trace)
            self.store.save(session)

        def children():
            for name in (*supervisor.records, *supervisor.external):
                if supervisor.records.get(name) and supervisor.records[name].state in {'stopped', 'exited'}:
                    continue
                if supervisor.poll(name) is not None:
                    reject('Required process exited: ' + name, FailureCode.RUNTIME_PROCESS_DIED)

        def canceled():
            if cancel and cancel():
                reject('User canceled workbay session', FailureCode.USER_ABORT)

        def start(name):
            if name in supervisor.external:
                record('reuse', component=name, identity=supervisor.external[name].to_dict())
            else:
                argv = backend.command(name, execution, directory / 'execution.json')
                supervisor.ensure(name, argv, dict(os.environ))
                record('start', component=name, argv=argv)

        with interruption_scope():
            try:
                session.move(State.PREFLIGHT)
                execution = compile_execution(planner, plan, backend)
                record('inputs_config', inputs=execution['inputs'], contract_sha256=execution['contract_sha256'])
                atomic_json(directory / 'execution.json', execution)
                if execution['inputs']['nfc']:
                    reject('NOT_IMPLEMENTED: isolated NFC node adapter; nfc=true cannot execute')
                if external:
                    # Only a fake base created with this exact execution contract
                    # may be reused. Identity alone is insufficient.
                    if set(external) != {'base_driver'}:
                        reject('NOT_IMPLEMENTED: external mapping/bridge replacement or takeover')
                    from washbot_debug_control.supervisor.ownership import inspect_pid
                    identity = external['base_driver']
                    if inspect_pid(identity.pid) != identity:
                        reject('External base identity changed')
                    argv = Path('/proc/%d/cmdline' % identity.pid).read_bytes().split(b'\0')
                    args = [a.decode() for a in argv if a]
                    if args[1:3] != ['-m', 'washbot_debug_tests.workbay_fake'] or '--contract' not in args:
                        reject('External process is not the reviewed fake base')
                    supplied = json.loads(Path(args[args.index('--contract') + 1]).read_text())
                    if supplied != execution or args[args.index('--component') + 1] != 'base_driver':
                        reject('External base profile/backend/config mismatch')
                    supervisor.reuse('base_driver', identity)
                from .workbay_ros import WorkbayROS
                candidate = WorkbayROS(execution, children, canceled)
                ros = candidate.__enter__()
                session.move(State.STARTING)
                for stage in execution['stages']:
                    children()
                    canceled()
                    op = stage['operation']
                    record('operation', operation=op, component=stage.get('component'))
                    if op == 'environment':
                        backend.validate()
                    elif op == 'ensure_base':
                        start('base_driver')
                        ros.wait_protocol(armed=False)
                        record('peer_config', evidence=ros.verify_peer('fake_protocol5'))
                        record('protocol5', evidence=ros.protocol_evidence())
                    elif op == 'replace_owned':
                        if stage['component'] in supervisor.external:
                            reject('External replacement forbidden')
                    elif op == 'resolve_device':
                        if execution['inputs']['serial'] != '/dev/washbot_debug_fake':
                            reject('Unimplemented device resolver')
                    elif op == 'readiness':
                        ros.check_dependencies()
                    elif op == 'start_component':
                        start(stage['component'])
                        if stage['component'] == 'workbay_mapping':
                            ros.wait_stack()
                            record('peer_config', evidence=ros.verify_peer('mode48_safety_gate'))
                        else:
                            active = True
                            ros.wait_protocol(armed=True)
                            record('readiness', evidence=ros.protocol_evidence())
                    elif op == 'program':
                        ros.nav2_readiness()
                        record('nav2_readiness', evidence=ros.readiness_evidence)
                    elif op == 'user_gate':
                        session.move(State.READY)
                        session.move(State.WAITING_USER)
                        answer = confirm(stage) if confirm else execution['inputs'].get('start')
                        if answer != 'START':
                            reject('Exact START confirmation absent', FailureCode.USER_ABORT)
                        # Confirmation may take time; no stale cached lease can
                        # authorize the subsequent request.
                        children()
                        ros.assert_health()
                        session.move(State.RUNNING)
                        record('user_gate', accepted=True)
                    elif op == 'service':
                        ros.assert_health()
                        ros.request_start()
                        record('task_request', response=ros.start_response)
                    elif op == 'monitor':
                        ros.monitor()
                        record('monitor', evidence=ros.status_evidence())
                    elif op == 'stop_component':
                        supervisor.stop(supervisor.records[stage['component']])
                        active = False
                        record('stop', component=stage['component'])
                    else:
                        reject('NOT_IMPLEMENTED operation: ' + op)
                session.move(State.COMPLETING)
                session.result = 'COMPLETED'
            except (Exception, KeyboardInterrupt) as error:
                code = error.code if isinstance(error, ControlError) else FailureCode.USER_ABORT if isinstance(error, KeyboardInterrupt) else FailureCode.LEGACY_FAILURE
                session.result = code.value
                session.failure_reason = {'code': code.value, 'reason': str(error)}
                if code == FailureCode.USER_ABORT:
                    session.abort_reason = str(error)
                    session.move(State.ABORTING)
                    session.move(State.ABORTED)
                else:
                    session.move(State.FAILED)
                record('failure', failure=session.failure_reason,
                       observed=ros.protocol_evidence() if ros is not None and ros.node is not None else None,
                       service_response=getattr(ros, 'start_response', None))
            finally:
                shield_cleanup()
                if active and ros is not None:
                    try:
                        evidence = ros.abort_confirm()
                        record('abort_confirmed', evidence=evidence)
                    except Exception as error:
                        cleanup_errors.append({'component': 'abort_confirmation', 'reason': str(error)})
                        record('abort_unconfirmed', reason=str(error))
                session.move(State.CLEANING)
                cleanup_errors.extend(supervisor.rollback())
                if ros is not None:
                    try:
                        ros.__exit__(None, None, None)
                    except Exception as error:
                        cleanup_errors.append({'component': 'ros_context', 'reason': str(error)})
                if cleanup_errors:
                    session.failure_reason = {'code': 'CLEANUP_FAILED', 'reason': cleanup_errors,
                                              'primary_failure': session.failure_reason}
                    session.result = 'CLEANUP_FAILED'
                    session.move(State.CLEANUP_FAILED)
                else:
                    session.move(State.COMPLETED if session.result == 'COMPLETED' else State.CLEANED)
                session.end_time = now()
                record('cleanup', errors=cleanup_errors, retention='scoped_cleanup',
                       hardware_acceptance='NOT_TESTED')
                atomic_json(directory / 'result.json', {'result': session.result, 'state': session.state,
                            'contract_sha256': execution['contract_sha256'] if execution else None,
                            'failure': session.failure_reason, 'hardware_acceptance': 'NOT_TESTED'})
        return session
