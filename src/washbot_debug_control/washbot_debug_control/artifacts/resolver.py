"""Select artifacts without inventing acquisition provenance or transforming geometry."""
from dataclasses import dataclass, asdict
from pathlib import Path
import hashlib


@dataclass(frozen=True)
class ArtifactReference:
    path: str
    kind: str
    provenance: str
    source_session_id: str = 'UNKNOWN'
    frame_id: str = 'UNKNOWN'
    issues: tuple = ()

    def to_dict(self):
        return asdict(self)


class ArtifactResolver:
    def __init__(self, manifests=()):
        self.manifests = list(manifests)
        for record in self.manifests:
            if not isinstance(record, dict) or any(not isinstance(record.get(key), str) or not record[key].strip() for key in ('type', 'path')):
                raise ValueError('Artifact records require nonempty string type and path')
            if 'valid' in record and not isinstance(record['valid'], bool):
                raise ValueError('Artifact valid must be a boolean')
            for key in ('source_session_id', 'session_id', 'frame_id', 'created_at', 'sha256'):
                if key in record and (not isinstance(record[key], str) or not record[key].strip()):
                    raise ValueError('Invalid artifact metadata: ' + key)

    def resolve(self, kind, *, path=None, session=None, latest=False, frame=None):
        if sum([path is not None, session is not None, bool(latest)]) != 1:
            raise ValueError('Select explicit path, session artifact OR latest compatible')
        candidates = [m for m in self.manifests if m.get('type') == kind]
        if path is not None:
            chosen = Path(path).resolve()
            candidates = [m for m in candidates if Path(m['path']).resolve() == chosen]
            if not chosen.is_file() or not chosen.stat().st_size:
                raise ValueError('Missing or empty artifact')
            if not candidates:
                return ArtifactReference(str(chosen), kind, 'LEGACY_UNVERIFIED', issues=('NO_PROVENANCE',))
        elif session is not None:
            candidates = [m for m in candidates if m.get('session_id') == session]
        checked = []
        for m in candidates:
            p = Path(m['path']).resolve()
            if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest() != m.get('sha256'):
                if path is not None:
                    raise ValueError('Artifact hash mismatch')
                continue
            if m.get('valid') is not True or m.get('source_session_id', 'UNKNOWN') == 'UNKNOWN':
                continue
            if frame is not None and m.get('frame_id') != frame:
                if path is not None:
                    raise ValueError('Artifact frame mismatch')
                continue
            if kind in {'wheel_stops', 'vehicle_envelope'} and m.get('frame_id', 'UNKNOWN') == 'UNKNOWN':
                continue
            checked.append(m)
        if not checked:
            if path is not None:
                return ArtifactReference(str(chosen), kind, 'LEGACY_UNVERIFIED', issues=('ACQUISITION_UNPROVEN',))
            raise ValueError('No compatible artifact with proven acquisition')
        if latest:
            # Manifest timestamp only; file mtime is not acquisition evidence.
            checked.sort(key=lambda m: (m.get('created_at', ''), m['path']), reverse=True)
        elif len(checked) != 1:
            raise ValueError('Ambiguous artifact selection; specify a path')
        m = checked[0]
        return ArtifactReference(str(Path(m['path']).resolve()), kind, 'VERIFIED_MANIFEST', m['source_session_id'], m.get('frame_id', 'UNKNOWN'))
