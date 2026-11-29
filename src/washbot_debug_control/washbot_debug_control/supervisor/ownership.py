"""Read-only Linux identity snapshots. A PID file never grants kill authority."""
from dataclasses import asdict, dataclass
from enum import Enum
from pathlib import Path
import hashlib
from ..model import ControlError, FailureCode


class ProcessOwnership(str, Enum):
    OWNED_BY_SESSION = 'OWNED_BY_SESSION'
    ADOPTED_READ_ONLY = 'ADOPTED_READ_ONLY'
    EXTERNAL_REUSED = 'EXTERNAL_REUSED'
    TRANSFERRED = 'TRANSFERRED'
    UNKNOWN_OWNERSHIP = 'UNKNOWN_OWNERSHIP'


@dataclass(frozen=True)
class Identity:
    pid: int
    birth: str
    boot_id: str
    uid: int
    executable: str
    argv_sha256: str
    pgid: int
    sid: int


def inspect_pid(pid, proc_root=Path('/proc')):
    if not isinstance(pid, int) or pid <= 1:
        raise ControlError(FailureCode.CONFIG_ERROR, 'Invalid process identity')
    path = Path(proc_root)/str(pid)
    try:
        first = (path/'stat').read_text()
        fields = first[first.rfind(')')+2:].split()
        if fields[0] == 'Z':
            raise ValueError('Zombie is not reusable')
        identity = Identity(pid, fields[19], (Path(proc_root)/'sys/kernel/random/boot_id').read_text().strip(),
                            path.stat().st_uid, str((path/'exe').resolve(strict=True)),
                            hashlib.sha256((path/'cmdline').read_bytes()).hexdigest(), int(fields[2]), int(fields[3]))
        if (path/'stat').read_text().split(')')[-1].split()[19] != identity.birth:
            raise ValueError('Identity changed while observing')
        return identity
    except (OSError, ValueError, IndexError) as error:
        raise ControlError(FailureCode.DEPENDENCY_MISSING, 'Process identity unavailable or stale') from error


@dataclass
class ExternalProcess:
    component: str
    identity: Identity
    ownership: ProcessOwnership
    observer: object

    def alive(self):
        try:
            return self.observer(self.identity.pid) == self.identity
        except ControlError:
            return False

    def to_dict(self):
        return {'component': self.component, 'identity': asdict(self.identity),
                'ownership': self.ownership.value, 'started_by_session': False,
                'state': 'running' if self.alive() else 'identity_lost'}
