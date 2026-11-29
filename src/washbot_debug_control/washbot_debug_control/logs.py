"""Bounded reads of existing logs. No ROS initialization or component actions."""
import json
from pathlib import Path

COMPONENTS=('all','task','base','mapping','camera','ros')
MATCH={'base':('base','protocol','mcu'),'mapping':('mapping','slam','rtab','ekf'),
       'camera':('camera','oak','photo','geometry')}


def entries(root,store,component='all'):
    if component not in COMPONENTS:raise ValueError('Unknown log component')
    root=Path(root);rows=[]
    directories=[store.directory]
    if component=='task':
        manifests=[p for p in store.directory.glob('*/session.json')
                   if not p.is_symlink() and p.resolve().is_relative_to(store.directory.resolve())]
        manifests=sorted(manifests,key=lambda p:p.stat().st_mtime,reverse=True)[:100]
        current=[]
        for p in manifests:
            if p.stat().st_size>1048576:continue
            try:
                if json.loads(p.read_text()).get('state') in ('RUNNING','READY','STARTING','WAITING_USER'):
                    current.append(p)
            except (ValueError,OSError):continue
        selected=(current or manifests)[:1]
        directories=[p.parent/'logs' for p in selected]
        # Manual status and effective settings are recorded in session metadata.
        # Include them alongside worker logs without following external symlinks.
        for manifest in selected:
            for p in (manifest, manifest.parent/'effective_config.json'):
                if (p.is_symlink() or not p.is_file()
                        or not p.resolve().is_relative_to(store.directory.resolve())):
                    continue
                rows.append({'path':str(p),'modified':p.stat().st_mtime,'size':p.stat().st_size})
    else:directories.append(Path.home()/'.ros/log')
    # Only known log roots; do not scan the workspace, start diagnostics or tail devices.
    directories.extend(root/p for p in ('log','log_v2') if component!='task')
    for directory in directories:
        if not directory.is_dir():continue
        found=[]
        for pattern in ('*/*.log','*/*/*.log','*/*.json','*.log'):
            found.extend(directory.glob(pattern))
        for p in found:
            if p.is_symlink() or not p.is_file() or not p.resolve().is_relative_to(directory.resolve()):continue
            if component in MATCH and not any(k in str(p).lower() for k in MATCH[component]):continue
            if p.suffix=='.json' and p.name!='session.json':continue
            rows.append({'path':str(p),'modified':p.stat().st_mtime,'size':p.stat().st_size})
    return sorted({r['path']:r for r in rows}.values(),key=lambda r:r['modified'],reverse=True)[:100]


def _is_error(line):
    if line.startswith('{'):
        try:
            row = json.loads(line)
        except ValueError:
            pass
        else:
            if isinstance(row, dict) and 'event' in row and 'error_code' in row:
                return row['error_code'] is not None
    return any(word in line.lower() for word in ('error','fail','fatal','故障','失败'))


def read_recent(root,store,component='all',errors=False,limit=100):
    if not 1<=limit<=1000:raise ValueError('Log limit must be 1..1000')
    result=[]
    for row in entries(root,store,component)[:10]:
        p=Path(row['path'])
        with p.open('rb') as handle:
            handle.seek(max(0,row['size']-65536));text=handle.read(65536).decode('utf-8',errors='replace')
        lines=text.splitlines()
        if errors:lines=[s for s in lines if _is_error(s)]
        if lines:result.append({**row,'lines':lines[-limit:]})
    return result
