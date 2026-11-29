"""Explicit environment/bootstrap plans; construction never runs a shell."""
import json
import os
import re
import subprocess
from contextlib import contextmanager
from dataclasses import asdict, dataclass
from pathlib import Path
from .model import ControlError, FailureCode

DEVICE_VARIABLES = ('BASE_TRANSPORT', 'BASE_LOCAL_IP', 'BASE_MCU_IP', 'BASE_MCU_PORT',
                    'BASE_LOCAL_PORT', 'BASE_PROTOCOL_VERSION', 'C1_SERIAL_PORT')


@contextmanager
def scoped_overrides(overrides):
    """Apply mode exports around ROS context creation; restore caller afterwards."""
    previous = {key: os.environ.get(key) for key in overrides}
    os.environ.update(overrides)
    try:
        yield
    finally:
        for key, value in previous.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value


@dataclass(frozen=True)
class EffectiveEnvironment:
    values: dict
    sources: tuple[str, ...]

    def public(self):
        # Keep inherited secrets out of reports, including unlabelled values.
        allowed = {'ROS_DISTRO', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'ROS2_WS',
                   'ROS2CLI_DISABLE_DAEMON', 'PYTHONPATH', 'AMENT_PREFIX_PATH',
                   'C1_SERIAL_PORT', 'WASHBOT_SEMANTIC_REAL'}
        allowed.update(DEVICE_VARIABLES)
        return {'status': 'RESOLVED', 'sources': self.sources,
                'values': {k: v for k, v in self.values.items() if k in allowed}}


@dataclass(frozen=True)
class EnvironmentPlan:
    workspace: str
    distro: str
    sources: tuple[str, ...]
    overrides: dict
    differences: tuple[str, ...] = ()
    unset: tuple[str, ...] = ()

    @classmethod
    def build(cls, root, mode, environment=None):
        env = os.environ if environment is None else environment
        workspace = str(Path(root).resolve())
        if env.get('ROS2_WS') and Path(env['ROS2_WS']).resolve() != Path(workspace):
            raise ControlError(FailureCode.CONFIG_ERROR,
                               'Inherited ROS2_WS differs from selected repository; use a clean shell')
        distro = env.get('ROS_DISTRO') or 'humble'
        if distro != 'humble':
            raise ControlError(FailureCode.CONFIG_ERROR, 'Frozen runtime requires ROS Humble')
        from .profiles.loader import config_directory, safe_yaml
        import yaml
        defaults = safe_yaml((config_directory()/'runtime_bindings.yaml').read_text())['environment_defaults']
        domain = env.get('ROS_DOMAIN_ID') or '0'
        if not re.fullmatch(r'[0-9]+', domain):
            raise ControlError(FailureCode.CONFIG_ERROR, 'ROS_DOMAIN_ID must be a nonnegative integer')
        local = env.get('ROS_LOCALHOST_ONLY') or '1'
        if local not in {'0','1'}:raise ControlError(FailureCode.CONFIG_ERROR,'Invalid ROS locality')
        if int(domain) == 0: local = '0'
        if local not in {'0', '1'} or (env.get('WASHBOT_DRY_RUN') or '0') not in {'0', '1'}:
            raise ControlError(FailureCode.CONFIG_ERROR, 'Invalid ROS locality/dry-run value')
        overrides = {'ROS2_WS': workspace, 'ROS_DISTRO': distro, 'ROS_DOMAIN_ID': domain,
                     'ROS_LOCALHOST_ONLY': local, 'ROS2CLI_DISABLE_DAEMON': env.get('ROS2CLI_DISABLE_DAEMON') or '1'}
        for key in DEVICE_VARIABLES:
            overrides[key] = (env.get(key) or defaults[key])
        if str(mode) in {'47', '48.1', '48.1-legacy', '48.2'}:
            overrides.update(BASE_TRANSPORT='udp', BASE_PROTOCOL_VERSION='5.0')
        for key in ('C1_SERIAL_PORT', 'PYTHONPATH'):
            if key in env:
                overrides[key] = env[key]
        if str(mode) in {'47', '48.2'}:
            overrides['WASHBOT_SEMANTIC_REAL'] = '1'
        prefix = Path(env.get('WASHBOT_V2_CANDIDATE_PREFIX') or Path(workspace)/'install_v2')
        if prefix.resolve() != Path(workspace)/'install_v2':
            raise ControlError(FailureCode.CONFIG_ERROR, 'Candidate install must belong to selected workspace')
        return cls(workspace, distro, (f'/opt/ros/{distro}/setup.bash', str(prefix/'local_setup.bash')), overrides)


    def to_dict(self):
        return {**asdict(self), 'status': 'PLANNED_NOT_SOURCED', 'runtime_effective_value': 'NOT_OBSERVED'}

    def bootstrap(self, command):
        # Positional arguments prevent shell interpolation of paths/argv.
        return ['bash', '--noprofile', '--norc', '-c',
                'set -e; source "$1" >&2; source "$2" >&2; shift 2; exec "$@"',
                'washbot-bootstrap', *self.sources, *command]

    def resolve(self, environment=None):
        if os.name != 'posix' or any(not Path(p).is_file() for p in self.sources):
            raise ControlError(FailureCode.DEPENDENCY_MISSING, 'NOT_AVAILABLE: Linux ROS setup files required')
        inherited = dict(os.environ if environment is None else environment)
        inherited.update(self.overrides)
        for key in self.unset:
            inherited.pop(key, None)
        result = subprocess.run(self.bootstrap(['python3', '-c', 'import json,os; print(json.dumps(dict(os.environ)))']),
                                env=inherited, capture_output=True, timeout=30)
        if result.returncode:
            raise ControlError(FailureCode.DEPENDENCY_MISSING, 'ROS bootstrap failed; raw environment/output is not persisted')
        values = json.loads(result.stdout)
        if values.get('ROS_DISTRO') != self.distro:
            raise ControlError(FailureCode.CONFIG_ERROR, 'Sourced ROS distro differs from plan')
        return EffectiveEnvironment(values, self.sources)


def robot_state_command(root, directory, *, isolated=False):
    """Session-scoped workaround for one observed damaged ARM urdfdom image.

    No system file is replaced. Unknown originals are refused outside isolation.
    Explicit isolated selection still requires the exact reviewed substitute
    and its installed Debian package manifest.
    """
    import hashlib
    import platform
    import yaml
    from .profiles.loader import config_directory, safe_yaml
    if isolated:
        from washbot_debug_tests.stack_preparation import assert_isolation
        assert_isolation()
    rules=safe_yaml((config_directory()/'runtime_bindings.yaml').read_text())['runtime_compatibility']['urdfdom_model']
    command=['ros2','run','robot_state_publisher','robot_state_publisher']
    evidence={'workaround_applied':False}
    damaged=Path(rules['observed_path'])
    if platform.machine()=='aarch64' and damaged.is_file():
        observed=source_record(damaged);evidence['original']=observed
        checksum=hashlib.md5(damaged.read_bytes()).hexdigest()
        packaged=Path(rules['original_package_manifest']).read_text().splitlines()
        rows=[line.split() for line in packaged if line.split()[-1]==str(damaged).lstrip('/')]
        if len(rows)!=1:raise ControlError(FailureCode.DEPENDENCY_MISSING,'URDF package checksum source missing')
        if checksum!=rows[0][0]:
            if observed['sha256']!=rules['observed_bad_sha256'] and not isolated:
                raise ControlError(FailureCode.DEPENDENCY_MISSING,'Unreviewed URDF library mismatch; startup blocked')
            substitute=Path(rules['verified_substitute'])
            verified=source_record(substitute)
            packaged=Path(rules['substitute_package_manifest']).read_text().splitlines()
            rows=[line.split() for line in packaged if line.split()[-1]==str(substitute).lstrip('/')]
            if verified['sha256']!=rules['verified_sha256'] or len(rows)!=1 or hashlib.md5(substitute.read_bytes()).hexdigest()!=rows[0][0]:
                raise ControlError(FailureCode.DEPENDENCY_MISSING,'Candidate URDF library verification failed')
            command=['env','LD_PRELOAD='+str(substitute),*command]
            evidence.update(workaround_applied=True,substitute=verified,
                original_matches_prior_observation=observed['sha256']==rules['observed_bad_sha256'],
                selection='EXPLICIT_ISOLATED_VERIFIED_SUBSTITUTE' if isolated else 'REVIEWED_ORIGINAL_MISMATCH',
                scope='THIS_CHILD_ONLY; system/production unchanged')
    root=Path(root);directory=Path(directory)
    source=root/'src/washbot_description/urdf/washbot_navigation.urdf.xacro'
    urdf=subprocess.check_output(['xacro',str(source)],text=True,timeout=10)
    import xml.etree.ElementTree as ET
    tree=ET.fromstring(urdf)
    if any(j.get('type')!='fixed' for j in tree.findall('joint')) or tree.findall('.//plugin'):
        raise ControlError(FailureCode.CONFIG_ERROR,'Only reviewed fixed navigation URDF supported')
    path=directory/'robot-description.yaml'
    path.write_text(yaml.safe_dump({'robot_state_publisher':{'ros__parameters':{'robot_description':urdf,'use_sim_time':False}}}))
    evidence.update(urdf_source=source_record(source),parameters=source_record(path))
    return command+['--ros-args','-r','__node:=robot_state_publisher','--params-file',str(path)],evidence


def source_record(path):
    import hashlib
    path = Path(path)
    return {'path': str(path), 'realpath': str(path.resolve()),
            'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


def parameters(path):
    import yaml
    data = yaml.safe_load(Path(path).read_text())
    return next(v['ros__parameters'] for v in data.values() if isinstance(v, dict) and 'ros__parameters' in v)


def process_sources():
    from .supervisor.ownership import inspect_pid
    result = []
    terms = ('base_driver_node', 'protocol5_', 'follow_debug_motion_bridge', 'motion_gate',
             'sllidar_node', 'scan_fov_stitch', 'robot_state_publisher', 'ekf_node',
             'odom_trust_scheduler', 'task_manager', 'robot_state_aggregator',
             'vehicle_lidar_follow', 'vehicle_geometry_follow', 'mode48_', 'controller_server')
    for folder in Path('/proc').glob('[0-9]*'):
        try:
            args = [x.decode() for x in (folder/'cmdline').read_bytes().split(b'\0') if x]
            if not args or not any(Path(arg).name == term or (term.endswith('_') and Path(arg).name.startswith(term) and '.' not in Path(arg).name) for term in terms for arg in args[:3]):
                continue
            identity = inspect_pid(int(folder.name))
            if identity is None:
                continue
            env = {}
            for item in (folder/'environ').read_bytes().split(b'\0'):
                k, _, v = item.partition(b'=')
                if k in (b'ROS_DOMAIN_ID', b'ROS_LOCALHOST_ONLY', b'AMENT_PREFIX_PATH', b'PYTHONPATH'):
                    env[k.decode()] = v.decode()
            configs = []
            for n, arg in enumerate(args[:-1]):
                if arg == '--params-file' and Path(args[n+1]).is_file():
                    configs.append(source_record(args[n+1]))
            paths = [source_record(p) for p in args[:4] if Path(p).is_absolute() and Path(p).is_file()]
            result.append({'identity': identity.__dict__, 'pid': int(folder.name), 'argv': args,
                           'cwd': str((folder/'cwd').resolve()), 'environment': env,
                           'config_files': configs, 'entry_files': paths,
                           'ownership': 'EXTERNAL_READ_ONLY'})
        except (ControlError, OSError, ValueError, UnicodeError) as error:
            result.append({'pid': int(folder.name), 'identity_error': str(error)})
    return result
