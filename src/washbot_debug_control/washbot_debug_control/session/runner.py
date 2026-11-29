"""Shared finite component lifecycle; unsupported runtime operations reject."""
from ..model import ControlError, FailureCode, CheckStatus
from ..safety.client import SafetyClient
from ..supervisor.process import Supervisor
from .manifest import now
from .state import State


class SessionRunner:
    def __init__(self, store, safety=None, supervisor_factory=Supervisor):
        self.store, self.safety = store, safety or SafetyClient()
        self.supervisor_factory = supervisor_factory

    def dry_run(self, plan, profile, root, effective):
        session = self.store.create(plan, profile, root, effective)
        session.result, session.end_time = "PLAN_ONLY", now()
        self.store.save(session)
        return session

    def execute(self, *args, **kwargs):
        from .signals import interruption_scope
        with interruption_scope():
            return self._execute(*args, **kwargs)

    def _execute(self, plan, profile, root, effective, checks, commands, workload=None, confirm=None, expected_exits=(), session=None, start_dependencies=None):
        session = session or self.store.create(plan, profile, root, effective)
        supervisor = self.supervisor_factory(session.session_id, self.store.directory / session.session_id)
        def persist(current):
            current.processes = supervisor.manifest()
            self.store.save(current)
        session._persist = persist
        try:
            if not plan.runtime_supported or plan.implementation != "native_v2":
                raise ControlError(FailureCode.LEGACY_FAILURE, "NOT_IMPLEMENTED: native runtime/ownership adapter required; legacy fallback disabled")
            session.move(State.PREFLIGHT)
            session.readiness_results = [check.to_dict() for check in checks]
            if any(check.status != CheckStatus.PASS for check in checks):
                raise ControlError(FailureCode.READINESS_FAILED, "Required checks include non-PASS; SKIP is not authorization")
            if start_dependencies is not None:
                session.move(State.STARTING)
                start_dependencies(supervisor)
            if plan.motion_capable:
                query = self.safety.request("query")
                session.readiness_results.append(query.to_dict())
                if query.status != CheckStatus.PASS:
                    raise ControlError(FailureCode.SAFETY_NOT_READY, query.reason)
            if session.state != State.STARTING:
                session.move(State.STARTING)
            for component, command in commands:
                supervisor.start(component, command)
            session.move(State.READY)
            if plan.motion_capable:
                session.move(State.WAITING_USER)
                if confirm is None or confirm() != "START":
                    raise ControlError(FailureCode.USER_ABORT, "START confirmation absent")
            session.move(State.RUNNING)
            if workload:
                workload(supervisor)
            if any(item["component"] in expected_exits and item["returncode"] not in (None, 0) for item in supervisor.status()):
                raise ControlError(FailureCode.READINESS_FAILED, "Existing finite observer returned a failure exit code")
            if any(item["returncode"] is not None and (item["component"] not in expected_exits or item["returncode"] != 0) for item in supervisor.status()):
                raise ControlError(FailureCode.RUNTIME_PROCESS_DIED, "Required owned process exited unexpectedly")
            session.move(State.COMPLETING)
            session.move(State.COMPLETED)
            session.result = "COMPLETED"
        except (Exception, KeyboardInterrupt) as error:
            code = error.code if isinstance(error, ControlError) else FailureCode.USER_ABORT if isinstance(error, KeyboardInterrupt) else FailureCode.RUNTIME_ERROR
            session.failure_reason = {"code": code.value, "reason": str(error)}
            if code == FailureCode.USER_ABORT:
                session.abort_reason = str(error)
                session.move(State.ABORTING)
                session.move(State.ABORTED)
            else:
                session.move(State.FAILED)
            session.result = code.value
        finally:
            from .signals import shield_cleanup
            shield_cleanup()
            # Existing safety transport must precede process cleanup on failure/abort.
            if plan.motion_capable and session.result != "COMPLETED":
                try:
                    session.readiness_results.append(self.safety.stop(session.result).to_dict())
                except Exception as error:
                    session.readiness_results.append({"name": "safety_stop", "status": "FAIL", "reason": str(error), "observed": {}})
            session.move(State.CLEANING)
            cleanup_errors = supervisor.rollback()
            session.processes = supervisor.manifest()
            if cleanup_errors:
                session.move(State.FAILED)
                session.failure_reason = {"code": FailureCode.CLEANUP_FAILED.value, "reason": cleanup_errors, "primary_failure": session.failure_reason}
                session.result = FailureCode.CLEANUP_FAILED.value
            else:
                session.move(State.CLEANED)
            session.end_time = now()
            self.store.save(session)
        return session
