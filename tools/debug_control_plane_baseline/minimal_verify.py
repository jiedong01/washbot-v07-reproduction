"""Independently verify historical Bash, the V2 entry and algorithm/field bytes."""
from pathlib import Path
import argparse,ast,hashlib,json,sys
import yaml
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/washbot_debug_control'))
sys.path.insert(0,str(Path(__file__).resolve().parent))
from integrity import frozen_changes,historical_bash_audit
from entry_integrity import verify_entry
from washbot_debug_control.profiles.loader import Registry

def verify(*,field_integrity=False):
    manifest=json.loads((ROOT/'tools/debug_control_plane_baseline/frozen_surface_sha256.json').read_text())
    assert len(manifest['files'])==597
    entry=verify_entry(ROOT)
    assert entry['status']=='PASS',entry
    history=historical_bash_audit(ROOT)
    if field_integrity:
        from verify_field_delta import verify as verify_field
        field=verify_field(ROOT,require_field=True)
        assert field['status']=='NO_UNAUTHORIZED_CHANGE',field['unreviewed_changes']
        integrity={'source_integrity':'FIELD_EXACT_PASS',
                   'strict_cloud_freeze':'DIFFERS_BY_REVIEWED_FIELD_BYTES',
                   'reviewed_field_differences':sorted(field['reviewed_field_differences'])}
    else:
        assert frozen_changes(ROOT,manifest['files'])==[]
        integrity={'strict_cloud_freeze':'PASS'}
    workflows=tuple(Registry.load(ROOT).modes)
    assert workflows==('auto','manual','camera','rtab','logs','dual_bay'),workflows
    for p in (ROOT/'src/washbot_debug_control').rglob('*.py'):ast.parse(p.read_text(),feature_version=(3,10))
    for p in (ROOT/'src/washbot_debug_control/config').glob('*'):
        if p.suffix=='.json':json.loads(p.read_text())
        elif p.suffix=='.yaml':yaml.safe_load(p.read_text())
    return {**integrity,'historical_bash':history,'current_v2_entry':entry,
            'algorithm_frozen_file_count':597,'workflow_count':len(workflows),'syntax':'PASS'}
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--field-integrity',action='store_true')
    print(json.dumps(verify(field_integrity=parser.parse_args().field_integrity)))
