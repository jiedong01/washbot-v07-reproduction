"""Keep the original freeze strict; separately account for exact reviewed field bytes."""
import hashlib
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/washbot_debug_control'))
sys.path.insert(0,str(Path(__file__).resolve().parent))
from integrity import frozen_changes, historical_bash_audit
from entry_integrity import verify_entry


def verify(root=ROOT, *, require_field=False):
    manifest=root/'tools/debug_control_plane_baseline/frozen_surface_sha256.json'
    frozen=json.loads(manifest.read_text())
    field=json.loads((root/'src/washbot_debug_control/config/field_baseline.json').read_text())
    observed=frozen_changes(root,frozen['files'])
    explained={}
    unknown=[]
    for name in observed:
        path=root/name
        actual=hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else 'MISSING'
        if actual==field['files'].get(name):
            explained[name]={'cloud_sha256':frozen['files'][name],'field_sha256':actual}
        else:unknown.append(name)
    # A field acceptance must preserve every reviewed field byte, even when a
    # reverted file would match the cloud baseline. Cloud CI remains separate.
    field_checks={}
    if require_field:
        for name, expected in field['files'].items():
            path=root/name
            actual=hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else 'MISSING'
            field_checks[name]={'expected':expected,'actual':actual}
            if actual!=expected:unknown.append(name)
    entry=verify_entry(root)
    unknown.extend(entry['invalid_files'])
    history=historical_bash_audit(root)
    extensions={}
    for name,sha in field['files'].items():
        if not name.startswith('scripts/photo_capture'):continue
        path=root/name
        actual=hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else 'MISSING'
        extensions[name]={'reviewed_sha256':sha,'actual_sha256':actual}
        if actual!=sha:unknown.append(name)
    return {'cloud_file_count':len(frozen['files']),'cloud_manifest_sha256':hashlib.sha256(manifest.read_bytes()).hexdigest(),
            'cloud_baseline_matches_field':not observed,'reviewed_field_differences':explained,
            'photo_extension':extensions,'unreviewed_changes':unknown,
            'status':'NO_UNAUTHORIZED_CHANGE' if not unknown and len(frozen['files'])==597 else 'FAIL',
            'historical_bash':history,'current_v2_entry':entry,
            'algorithm_freeze':{'file_count':len(frozen['files']),'manifest_preserved':len(frozen['files'])==597,
                                'unreviewed_files':[name for name in unknown if name in frozen['files']]},
            'field_exact_checks':field_checks,
            'field_delta_integrity':'KNOWN_AUTHORIZED_FIELD_DELTA' if require_field and not unknown else 'UNAUTHORIZED_ALGORITHM_CHANGE' if unknown else 'CLOUD_OR_REVIEWED_FIELD',
            'acceptance_scope':'FIELD_EXACT' if require_field else 'CLOUD_OR_FIELD'}


if __name__=='__main__':
    result=verify(require_field='--require-field' in sys.argv);print(json.dumps(result,ensure_ascii=False,indent=2))
    raise SystemExit(0 if result['status']=='NO_UNAUTHORIZED_CHANGE' else 1)
