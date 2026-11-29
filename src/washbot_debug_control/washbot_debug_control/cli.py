"""Six product workflows. Engineering probes live in the test harness."""
import argparse
import json
from pathlib import Path
import sys
from .profiles.loader import Registry
from .session.manifest import SessionStore
from .model import ControlError


def parser():
    p=argparse.ArgumentParser(description='WASHBOT V2')
    p.add_argument('--workspace',type=Path);p.add_argument('--session-dir',type=Path)
    sub=p.add_subparsers(dest='command')
    for name in ('menu','list','sessions'):sub.add_parser(name)
    for name in ('plan','run'):
        q=sub.add_parser(name);q.add_argument('feature',choices=('auto','manual','camera','rtab','logs','dual_bay'))
        q.add_argument('--action');q.add_argument('--session');q.add_argument('--component')
        q.add_argument('--capture-keys');q.add_argument('--start-camera',action='store_true',default=None)
        q.add_argument('--confirmation');q.add_argument('--dry-run',action='store_true')
    return p


def main(argv=None):
    a=parser().parse_args(argv)
    try:
        registry=Registry.load(a.workspace);store=SessionStore(a.session_dir or registry.root/'debug_sessions')
        if a.command in (None,'menu'):
            from .ui import menu
            return menu(registry,store,interactive=sys.stdin.isatty())
        if a.command=='list':result=[{'feature':k,'label':v['label']} for k,v in registry.modes.items()]
        elif a.command=='sessions':result=store.listing()
        else:
            from .workflows import plan_workflow,execute
            inputs={k:getattr(a,k) for k in ('action','session','component','capture_keys','start_camera','confirmation') if getattr(a,k) is not None}
            plan=plan_workflow(registry,a.feature,inputs)
            result=plan.to_dict() if a.command=='plan' or a.dry_run else execute(store,registry,a.feature,inputs)
            if hasattr(result,'to_dict'):result=result.to_dict()
        print(json.dumps(result,ensure_ascii=False,indent=2,default=str))
        session=result.get('session',result) if isinstance(result,dict) else {}
        return 2 if session.get('failure_reason') else 0
    except (ControlError,OSError,ValueError,EOFError) as error:
        print('[失败] '+str(error),file=sys.stderr);return 2


if __name__=='__main__':raise SystemExit(main())
