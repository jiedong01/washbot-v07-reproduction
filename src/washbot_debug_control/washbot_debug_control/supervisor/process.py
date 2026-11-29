import ctypes
import json
import os
import re
import signal
import subprocess
import threading
import uuid
from dataclasses import asdict, dataclass, field
from pathlib import Path
from ..model import ControlError, FailureCode
from ..storage import atomic_json, redact
from ..session.manifest import now
from .ownership import ProcessOwnership, ExternalProcess, inspect_pid


def birth_identity(process):
    if os.name == "nt":
        from ctypes import wintypes
        api = ctypes.WinDLL("kernel32", use_last_error=True).GetProcessTimes
        api.argtypes = [wintypes.HANDLE] + [ctypes.POINTER(wintypes.FILETIME)] * 4
        api.restype = wintypes.BOOL
        values = [wintypes.FILETIME() for _ in range(4)]
        if not api(int(process._handle), *(ctypes.byref(v) for v in values)):
            raise OSError(ctypes.get_last_error(), "Cannot verify process creation time")
        return str((values[0].dwHighDateTime << 32) | values[0].dwLowDateTime)
    text = Path(f"/proc/{process.pid}/stat").read_text()
    return text[text.rfind(")") + 2:].split()[19]


@dataclass
class ProcessRecord:
    component: str
    pid: int
    pgid: int | None
    session_id: str
    ownership_token: str
    birth_identity: str
    command: list
    started_at: str
    started_by_session: bool = True
    state: str = "running"
    signal_scope: str = "process_group"
    exit_code: int | None = None
    ownership: str = ProcessOwnership.OWNED_BY_SESSION.value
    created_by_session: str = ''
    transfer_history: list = field(default_factory=list)
    shutdown_signals: list = field(default_factory=list)
    shutdown_timeout: float = 1.0


class Supervisor:
    def __init__(self, session_id, directory):
        self.session_id, self.directory = session_id, Path(directory)
        self.token = uuid.uuid4().hex
        self.records, self.handles, self.threads = {}, {}, {}
        self.external, self.commands, self.environments = {}, {}, {}

    def _save(self):
        atomic_json(self.directory / "processes.json", self.manifest())

    def manifest(self):
        return [asdict(record) for record in self.records.values()] + [item.to_dict() for item in self.external.values()]

    def reuse(self, component, identity, observer=inspect_pid, read_only=False):
        if component in self.records or component in self.external:
            raise ControlError(FailureCode.CONFIG_ERROR, 'Component already registered')
        if observer(identity.pid) != identity:
            raise ControlError(FailureCode.PROCESS_START_FAILED, 'External identity changed; reuse refused')
        item = ExternalProcess(component, identity, ProcessOwnership.ADOPTED_READ_ONLY if read_only else ProcessOwnership.EXTERNAL_REUSED, observer)
        self.external[component] = item
        self._save()
        return item

    def ensure(self, component, command, environment=None):
        if component in self.external:
            raise ControlError(FailureCode.CONFIG_ERROR, 'External reuse needs explicit identity/profile verification')
        if component in self.records:
            record = self.records[component]
            if self.commands.get(component) != list(command) or self.environments.get(component) != dict(os.environ if environment is None else environment) or not self.owns(record) or self.handles[component].poll() is not None:
                raise ControlError(FailureCode.PROCESS_START_FAILED, 'Owned reuse identity/command mismatch')
            return record
        return self.start(component, command, environment)

    def poll(self, component):
        if component in self.external:
            return None if self.external[component].alive() else 'IDENTITY_LOST'
        return self.handles[component].poll()

    def transfer(self, component, receiver):
        """Explicit in-process owner transfer; never reconstruct ownership from disk."""
        if not isinstance(receiver,Supervisor) or component not in self.records:
            raise ControlError(FailureCode.HANDOFF_FAILED,'Retained live owner and known component required; detached adoption NOT_IMPLEMENTED')
        record = self.records[component]
        if receiver is self or component in receiver.records or component in receiver.external or not self.owns(record):
            raise ControlError(FailureCode.HANDOFF_FAILED, 'Ownership transfer identity/receiver invalid')
        for name in ('records', 'handles', 'threads', 'commands', 'environments'):
            getattr(receiver, name)[component] = getattr(self, name).pop(component)
        old_ownership=record.ownership
        record.session_id, record.ownership_token = receiver.session_id, receiver.token
        record.ownership=ProcessOwnership.TRANSFERRED.value
        record.transfer_history.append({'from': self.session_id, 'to': receiver.session_id, 'at': now()})
        # Persist the receiver first. A cross-process/restart transfer is not supported.
        try:
            receiver._save()
            self._save()
            atomic_json(self.directory/'handoff.json',{'status':'TRANSFERRED','component':component,
                'birth_identity':record.birth_identity,'command':record.command,'history':record.transfer_history,
                'scope':'LIVE_HANDLE_SAME_PROCESS_ONLY; not durable after orchestrator exit'})
        except OSError as error:
            for name in ('records', 'handles', 'threads', 'commands', 'environments'):
                getattr(self, name)[component] = getattr(receiver, name).pop(component)
            record.session_id, record.ownership_token = self.session_id, self.token
            record.transfer_history.pop()
            record.ownership=old_ownership
            raise ControlError(FailureCode.HANDOFF_FAILED, 'Transfer persistence failed; retained original handle ownership') from error
        return record

    def wait(self, component, timeout=None):
        import time
        start = time.monotonic()
        while self.poll(component) is None:
            if timeout is not None and time.monotonic()-start >= timeout:
                raise ControlError(FailureCode.TIMEOUT, 'Process wait deadline exceeded')
            time.sleep(.02)
        return self.poll(component)

    def start(self, component, command, environment=None, *, interactive=False, shutdown_timeout=1.0):
        import math
        if not math.isfinite(shutdown_timeout) or not 0 < shutdown_timeout <= 60:
            raise ControlError(FailureCode.CONFIG_ERROR, "Invalid process shutdown grace")
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", component):
            raise ControlError(FailureCode.CONFIG_ERROR, "Invalid component name")
        if component in self.records or component in self.external:
            raise ControlError(FailureCode.PROCESS_START_FAILED, "Component already registered; reuse requires explicit identity match")
        if not command or not all(isinstance(part, str) for part in command):
            raise ControlError(FailureCode.CONFIG_ERROR, "Command must be a nonempty argv list")
        if interactive and (os.name != 'posix' or not os.isatty(0)):
            raise ControlError(FailureCode.CONFIG_ERROR, 'Interactive component requires a foreground TTY')
        child_environment = dict(os.environ if environment is None else environment)
        # ROS writes the actual component diagnostics into the existing session.
        # Arbitrary child stdout still cannot leak credentials into manifests.
        child_environment['ROS_LOG_DIR'] = str(self.directory / 'logs' / component)
        try:
            process = subprocess.Popen(command, stdin=None if interactive else subprocess.DEVNULL,
                                       stdout=None if interactive else subprocess.PIPE,
                                       stderr=None if interactive else subprocess.STDOUT, env=child_environment,
                                       start_new_session=os.name != "nt",
                                       creationflags=subprocess.CREATE_NEW_PROCESS_GROUP if os.name == "nt" else 0)
            identity = birth_identity(process)
        except (OSError, ValueError) as error:
            # If registration fails after spawn, the retained handle still identifies our child.
            if "process" in locals() and process.poll() is None:
                process.terminate()
                process.wait(timeout=5)
            raise ControlError(FailureCode.PROCESS_START_FAILED, str(error)) from error
        record = ProcessRecord(component, process.pid, os.getpgid(process.pid) if os.name != "nt" else None,
                               self.session_id, self.token, identity, redact(list(command)), now(),
                               signal_scope="process_group" if os.name != "nt" else "retained_child_handle", created_by_session=self.session_id, shutdown_timeout=shutdown_timeout)
        self.records[component], self.handles[component] = record, process
        self.commands[component] = list(command)
        self.environments[component] = dict(os.environ if environment is None else environment)
        log = self.directory / "logs" / (component + ".log")
        log.parent.mkdir(parents=True, exist_ok=True)
        def drain():
            if interactive:
                process.wait()
                return
            with log.open("w", encoding="utf-8") as stream:
                stream.write(json.dumps({"event": "PROCESS_STARTED", "component": component, "pid": process.pid}, ensure_ascii=False) + "\n")
                stream.flush()
                reported = False
                for line in iter(process.stdout.readline, b""):
                    # Untrusted child stdout may contain unlabelled credentials.
                    # Keep it out of session manifests/logs rather than guess a redactor.
                    if not reported:
                        stream.write('{"event":"UNSTRUCTURED_OUTPUT_OMITTED"}\n')
                        stream.flush()
                        reported = True
            process.stdout.close()
        thread = threading.Thread(target=drain, daemon=True)
        self.threads[component] = thread
        thread.start()
        self._save()
        return record

    def owns(self, record):
        process = self.handles.get(record.component)
        if (self.records.get(record.component) is not record or not record.started_by_session
                or record.session_id != self.session_id or record.ownership_token != self.token
                or process is None or process.pid != record.pid):
            return False
        try:
            if birth_identity(process) != record.birth_identity:
                return False
            if os.name != "nt" and (os.getpgid(record.pid) != record.pgid or os.getsid(record.pid) != record.pid):
                return False
        except (OSError, IndexError):
            return False
        return True

    @staticmethod
    def _group_present(pgid):
        # Read kernel membership during shutdown. This is not authority to
        # signal any remaining member after its owned leader has exited.
        for proc in Path('/proc').glob('[0-9]*'):
            try:
                value=(proc/'stat').read_text()
                if int(value[value.rfind(')')+2:].split()[2])==pgid:
                    return True
            except (FileNotFoundError, ProcessLookupError):
                # /proc can return ENOENT or ESRCH when an enumerated process
                # exits before its stat is read. Neither is a surviving member.
                continue
            except (OSError,ValueError,IndexError) as error:
                raise ControlError(FailureCode.CLEANUP_FAILED,'Cannot observe remaining process group') from error
        return False

    def _verify_group_exited(self, record, timeout=1.0):
        if os.name == "nt":
            return
        # Launch parents may exit just before their children finish shutdown.
        # Observe the bounded grace via /proc, then retain one final existence
        # probe. Never send a termination signal after losing the leader.
        import time
        deadline = time.monotonic() + timeout
        while self._group_present(record.pgid) and time.monotonic()<deadline:
            time.sleep(.02)
        try:
            os.killpg(record.pgid, 0)
        except ProcessLookupError:
            return
        except OSError as error:
            raise ControlError(FailureCode.CLEANUP_FAILED, "Cannot verify process group exit") from error
        raise ControlError(FailureCode.CLEANUP_FAILED, "Leader exited with remaining group members; cannot prove their ownership")

    def _verify_output_closed(self, record, timeout):
        # An escaped setsid descendant may retain the pipe after the original
        # group has disappeared. A timed-out join is evidence of incomplete
        # cleanup, not successful cleanup. Never signal a PID inferred from it.
        thread = self.threads[record.component]
        thread.join(timeout=timeout)
        if thread.is_alive():
            raise ControlError(FailureCode.CLEANUP_FAILED,
                               "Child output remains open; descendant exit not proven")

    def stop(self, record, timeout=None):
        timeout = getattr(record, 'shutdown_timeout', 1.0) if timeout is None else timeout
        if isinstance(record, ExternalProcess):
            raise ControlError(FailureCode.CLEANUP_FAILED, 'EXTERNAL/REUSED process is never owned or killed')
        process = self.handles.get(record.component)
        if process is not None and process.poll() is not None and self.records.get(record.component) is record:
            # Never guess a process group identity once its leader has disappeared.
            self._verify_group_exited(record, timeout)
            self._verify_output_closed(record, timeout)
            record.state = "exited"
            record.exit_code = process.returncode
            self._save()
            return
        if not self.owns(record):
            raise ControlError(FailureCode.CLEANUP_FAILED, "Refusing to signal an unverified process")
        stages = (signal.SIGINT, signal.SIGTERM, signal.SIGKILL) if os.name != "nt" else (None, None)
        for stage in stages:
            if process.poll() is not None:
                break
            if not self.owns(record):
                raise ControlError(FailureCode.CLEANUP_FAILED, "Process identity changed during stop")
            try:
                if os.name == "nt":
                    process.terminate()  # Retained OS handle; never name-based taskkill.
                else:
                    os.killpg(record.pgid, stage)
                    record.shutdown_signals.append(int(stage))
                process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                continue
            except ProcessLookupError:
                break
        if process.poll() is None:
            raise ControlError(FailureCode.CLEANUP_FAILED, "Owned process did not exit")
        self._verify_group_exited(record, timeout)
        self._verify_output_closed(record, timeout)
        record.state = "stopped"
        record.exit_code = process.returncode
        self._save()

    def rollback(self):
        errors = []
        for record in reversed(list(self.records.values())):
            try:
                self.stop(record)
            except ControlError as error:
                errors.append({"component": record.component, "code": error.code.value, "reason": error.reason})
        return errors

    def status(self):
        return [{**asdict(record), "returncode": self.handles[name].poll()} for name, record in self.records.items()] + [
            {**item.to_dict(), 'returncode': self.poll(name)} for name, item in self.external.items()]

    def monitor(self, completion, lease_check=None, timeout=None, poll_interval=0.02):
        import time
        from ..model import CheckStatus
        started = time.monotonic()
        while True:
            if any(item["returncode"] is not None for item in self.status()):
                raise ControlError(FailureCode.RUNTIME_PROCESS_DIED, "Required session process exited")
            if lease_check is not None:
                results = lease_check()
                if any(result.status != CheckStatus.PASS for result in results):
                    raise ControlError(FailureCode.READINESS_FAILED, "Existing readiness lease no longer PASS")
            if completion():
                return
            if timeout is not None and time.monotonic() - started >= timeout:
                raise ControlError(FailureCode.TIMEOUT, "Session monitor deadline exceeded")
            time.sleep(poll_interval)
