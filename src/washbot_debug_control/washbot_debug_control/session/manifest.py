import json
import subprocess
import uuid
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
import yaml
from ..storage import atomic_json, captured_environment, redact
from .state import State, transition


def now():
    return datetime.now(timezone.utc).isoformat()


def git_state(root, extra_paths=()):
    import shutil
    git = shutil.which("git")
    if not git:
        candidate = Path("C:/Program Files/Git/cmd/git.exe")
        git = str(candidate) if candidate.is_file() else None
    if not git:
        return {"source_commit": "UNKNOWN", "branch": "UNKNOWN", "working_tree_state": "UNKNOWN"}
    def read(*args):
        result = subprocess.run([git, "-C", str(root), *args], capture_output=True, text=True, encoding="utf-8", timeout=10)
        return result.stdout.strip() if result.returncode == 0 else "UNKNOWN"
    # Runtime status covers V2 plus this execution's declared source files.
    # Do not rescan unrelated models, historical logs or build outputs. Exact
    # algorithm/field integrity is independently checked, not inferred here.
    scope=["src/washbot_debug_control","tools/debug_control_plane_baseline",
           "docs/debug_control_plane_v2",".github"]
    scope+=sorted(set(extra_paths)-set(scope))
    return {"source_commit": read("rev-parse", "HEAD"), "branch": read("branch", "--show-current"),
            "working_tree_state": read("status", "--porcelain", "--untracked-files=all", "--", *scope),
            "working_tree_state_scope": scope}


@dataclass
class Session:
    session_id: str
    requested_mode: str
    resolved_profile: str
    start_time: str = field(default_factory=now)
    end_time: str | None = None
    state: State = State.CREATED
    result: str | None = None
    failure_reason: dict | None = None
    abort_reason: str | None = None
    source_commit: str = "UNKNOWN"
    branch: str = "UNKNOWN"
    working_tree_state: str = "UNKNOWN"
    working_tree_state_scope: list = field(default_factory=list)
    owner_identity: dict | None = None
    motion_capable: bool = True
    effective_launch_args: dict = field(default_factory=dict)
    processes: list = field(default_factory=list)
    readiness_results: list = field(default_factory=list)
    artifacts: list = field(default_factory=list)
    history: list = field(default_factory=list)

    def move(self, target, reason=None):
        self.state = transition(self.state, target)
        self.history.append({"state": self.state.value, "at": now(), "reason": reason or self.state.value.lower()})
        if hasattr(self, '_persist'):
            self._persist(self)

    def to_dict(self):
        return asdict(self)


class SessionStore:
    def __init__(self, directory):
        self.directory = Path(directory)

    def create(self, plan, profile, root, effective):
        safe_mode = plan.mode.replace(".", "_").replace("-", "_")
        identifier = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S") + "_mode" + safe_mode + "_" + uuid.uuid4().hex[:12]
        path = self.directory / identifier
        path.mkdir(parents=True, mode=0o700)
        (path / "logs").mkdir(mode=0o700)
        paths=[]
        for source in effective.get('sources',[]) if isinstance(effective,dict) else []:
            if isinstance(source,dict) and source.get('path'):
                try:paths.append(str(Path(source['path']).resolve().relative_to(Path(root).resolve())))
                except ValueError:pass  # External sources carry their own hash, not Git status.
        session = Session(identifier, plan.mode, plan.resolved_mode, **(git_state(root,paths) if paths else git_state(root)))
        session.motion_capable = plan.motion_capable
        import os
        if os.name == 'posix':
            from ..supervisor.ownership import inspect_pid
            session.owner_identity = asdict(inspect_pid(os.getpid()))
        session.history.append({'state': 'CREATED', 'at': session.start_time, 'reason': 'Session directory allocated'})
        session.move(State.PLANNED)
        session.effective_launch_args = {step.component: step.details.get("args", {}) for step in plan.steps if step.action == "start_launch"}
        (path / "profile.yaml").write_text(yaml.safe_dump(redact(profile), allow_unicode=True, sort_keys=False), encoding="utf-8")
        atomic_json(path / "effective_config.json", {"configuration": effective, "environment": captured_environment(), "plan": plan.to_dict()})
        for name in ("processes", "readiness", "artifacts"):
            atomic_json(path / (name + ".json"), [])
        self.save(session)
        session._persist = self.save
        return session

    def save(self, session):
        path = self.directory / session.session_id
        if not path.is_dir():
            raise ValueError("Session must be created before saving")
        atomic_json(path / "session.json", session.to_dict())
        atomic_json(path / "processes.json", session.processes)
        atomic_json(path / "readiness.json", session.readiness_results)
        atomic_json(path / "artifacts.json", session.artifacts)

    def listing(self):
        return [json.loads(path.read_text(encoding="utf-8")) for path in sorted(self.directory.glob("*/session.json"))]
