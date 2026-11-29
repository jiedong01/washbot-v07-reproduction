import hashlib
import json
import yaml
from dataclasses import asdict, dataclass, field
from pathlib import Path
from ..model import ControlError, FailureCode
from ..profiles.schema import ARTIFACT_TYPES
from ..session.manifest import now
from ..storage import atomic_json


@dataclass(frozen=True)
class Artifact:
    type: str
    path: str
    session_id: str
    created_at: str
    source_mode: str
    frame_id: str
    sha256: str
    producer: str
    valid: bool
    issues: tuple[str, ...] = ()
    provenance: str = "session_output"
    source_artifacts: tuple[str, ...] = ()
    source_session_id: str = "UNKNOWN"
    observation_kind: str = "LEGACY_UNVERIFIED"
    validation_status: str = "UNVERIFIED"


def validate_artifact(artifact, session_id):
    issues = list(artifact.issues)
    path = Path(artifact.path)
    if artifact.session_id != session_id:
        issues.append("SESSION_MISMATCH")
    if not path.is_file() or path.stat().st_size == 0:
        issues.append("MISSING_OR_EMPTY")
    elif hashlib.sha256(path.read_bytes()).hexdigest() != artifact.sha256:
        issues.append("HASH_MISMATCH")
    return sorted(set(issues))


def validate_binding(artifacts):
    issues = []
    if len({a.session_id for a in artifacts}) != 1:
        issues.append("CROSS_SESSION_ARTIFACTS")
    if any(not a.valid or a.provenance != "session_output" for a in artifacts):
        issues.append("UNPROVEN_ARTIFACT")
    for artifact in artifacts:
        issues.extend(validate_artifact(artifact, artifact.session_id))
    frames = {a.frame_id for a in artifacts if a.type in {"map", "posegraph", "vehicle_envelope", "wheel_stops"}}
    if "UNKNOWN" in frames or len(frames) > 1:
        issues.append("FRAME_CONTRACT_UNKNOWN_OR_MISMATCH")
    return issues


class ArtifactManager:
    def __init__(self, directory, session_id, source_mode):
        self.directory, self.session_id, self.source_mode = Path(directory).resolve(), session_id, source_mode
        self.artifacts = []

    def register(self, kind, path, producer, frame_id="UNKNOWN", frame_proof=None, source_artifacts=(), source_session_id="UNKNOWN", frame_evidence=None, observation_kind="LEGACY_UNVERIFIED"):
        if kind not in ARTIFACT_TYPES:
            raise ControlError(FailureCode.ARTIFACT_INVALID, "Unknown artifact type")
        path = Path(path).resolve()
        if not path.is_file() or path.stat().st_size == 0:
            raise ControlError(FailureCode.ARTIFACT_INVALID, "Missing/empty artifact")
        issues = []
        provenance = "session_output" if path.is_relative_to(self.directory) else "external_unbound"
        if provenance == "external_unbound":
            issues.append("EXTERNAL_SESSION_UNPROVEN")
        if kind in {"vehicle_envelope", "wheel_stops"}:
            proven = False
            if frame_proof in {"frame_id", "header.frame_id"}:
                try:
                    data = yaml.safe_load(path.read_text(encoding="utf-8"))
                    observed = data.get("frame_id") if frame_proof == "frame_id" else data.get("header", {}).get("frame_id")
                    proven = isinstance(observed, str) and observed == frame_id and frame_id != "UNKNOWN"
                except (AttributeError, OSError, ValueError, yaml.YAMLError):
                    pass
            if not proven:
                frame_id = "UNKNOWN"
                issues.append("FRAME_UNKNOWN")
        if observation_kind not in {'REAL_OBSERVATION','ISOLATED_SYNTHETIC_INPUT','GEOMETRIC_PRIOR','DEMO','LEGACY_UNVERIFIED'}:
            raise ControlError(FailureCode.ARTIFACT_INVALID,'Unknown acquisition kind')
        if kind in {'map','posegraph'}:
            proven=False
            if frame_proof=='observed_map' and frame_evidence is not None:
                proof=Path(frame_evidence).resolve()
                if proof.is_relative_to(self.directory) and proof.is_file():
                    evidence=json.loads(proof.read_text())
                    proven=(evidence.get('session_id')==self.session_id==source_session_id
                        and evidence.get('producer')==producer and evidence.get('frame_id')==frame_id!='UNKNOWN'
                        and evidence.get('observation_kind')==observation_kind
                        and evidence.get('outputs',{}).get(str(path))==hashlib.sha256(path.read_bytes()).hexdigest()
                        and evidence.get('observation',{}).get('status')=='MAP_OBSERVED')
            if not proven:
                frame_id='UNKNOWN';issues.append('FRAME_OR_ACQUISITION_UNKNOWN')
        artifact = Artifact(kind, str(path), self.session_id, now(), self.source_mode, frame_id,
                            hashlib.sha256(path.read_bytes()).hexdigest(), producer, not issues, tuple(issues), provenance, tuple(source_artifacts), source_session_id, observation_kind, "VALIDATED" if not issues else "INVALID_OR_UNVERIFIED")
        self.artifacts.append(artifact)
        atomic_json(self.directory / "artifacts.json", [asdict(item) for item in self.artifacts])
        return artifact


def inspect_binding(paths, manifests=()):
    """An export session is not proof of a shared mapping acquisition session."""
    lookup = {str(Path(item['path']).resolve()): item for item in manifests}
    selected, issues = [], []
    for raw in paths:
        path = Path(raw).resolve()
        item = lookup.get(str(path))
        if item is None:
            issues.append('LEGACY_UNVERIFIED')
            continue
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != item.get('sha256'):
            issues.append('HASH_MISMATCH')
        if not item.get('valid'):
            issues.append('UNPROVEN_ARTIFACT')
        selected.append(item)
    sessions = {item.get('source_session_id', 'UNKNOWN') for item in selected}
    exports = {item.get('session_id', 'UNKNOWN') for item in selected}
    if len(sessions-{'UNKNOWN'}) > 1 or len(exports-{'UNKNOWN'}) > 1:
        issues.append('CROSS_SESSION_ARTIFACTS')
    if 'UNKNOWN' in sessions:
        issues.append('SOURCE_SESSION_UNKNOWN')
    frames = {item.get('frame_id', 'UNKNOWN') for item in selected if item.get('type') in {'map', 'posegraph', 'wheel_stops', 'vehicle_envelope'}}
    if 'UNKNOWN' in frames or len(frames) > 1:
        issues.append('FRAME_CONTRACT_UNKNOWN_OR_MISMATCH')
    from ..model import CheckResult, CheckStatus
    severe = {'CROSS_SESSION_ARTIFACTS', 'HASH_MISMATCH', 'UNPROVEN_ARTIFACT'}
    return CheckResult('artifact_binding', CheckStatus.FAIL if severe.intersection(issues) else CheckStatus.WARN if issues else CheckStatus.PASS,
                       ', '.join(sorted(set(issues))), {'issues': sorted(set(issues)), 'paths': [str(p) for p in paths]})
