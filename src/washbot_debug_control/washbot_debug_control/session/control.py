"""Request cancellation from a verified live finite-session owner, never its children."""
import json
import os
import re
import signal
import time
from pathlib import Path
from ..model import ControlError, FailureCode
from ..supervisor.ownership import Identity, inspect_pid


def request_stop(store, identifier, timeout=5.):
    if not re.fullmatch(r'[A-Za-z0-9_-]+',identifier):raise ValueError('Invalid session identifier')
    directory=store.directory/identifier
    if directory.is_symlink() or directory.stat().st_uid!=os.getuid() or directory.stat().st_mode & 0o077:
        raise ValueError('Untrusted session directory')
    path=directory/'session.json'
    if path.is_symlink() or path.stat().st_uid!=os.getuid():raise ValueError('Untrusted session manifest')
    data=json.loads(path.read_text())
    if data.get('end_time'):
        return {'status':'CLEANUP_CONFIRMED' if data['state'] in ('CLEANED','COMPLETED') else 'CLEANUP_FAILED','session':identifier,'already_finished':True}
    if data.get('motion_capable') is not False:
        raise ControlError(FailureCode.SAFETY_NOT_READY,'Motion-session cancellation needs its reviewed safety adapter')
    if not data.get('owner_identity'):raise ValueError('Session has no live owner identity; detached adoption is not supported')
    expected=Identity(**data['owner_identity'])
    if expected.pid==os.getpid() or inspect_pid(expected.pid)!=expected:
        raise ValueError('Session owner identity mismatch')
    os.kill(expected.pid,signal.SIGINT)
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        current=json.loads(path.read_text())
        if current.get('end_time'):
            return {'status':'CLEANUP_CONFIRMED' if current['state'] in ('CLEANED','COMPLETED') else 'CLEANUP_FAILED',
                    'session':identifier,'result':current.get('result'),'physical_stop':'NOT_TESTED'}
        time.sleep(.05)
    return {'status':'CANCEL_REQUESTED_STOP_UNCONFIRMED','session':identifier,'physical_stop':'NOT_TESTED'}
