"""Engineering-only finite core lifecycle harness, not a product menu entry."""
import argparse
import json
import os
from pathlib import Path
from washbot_debug_tests.registry import Registry
from washbot_debug_tests.planner import Planner
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_tests.stack_preparation import compile_stack,execute_stack

p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--session-dir',type=Path,required=True)
p.add_argument('command',choices=['prepare-stack']);p.add_argument('mode',choices=['47','48.1','48.1-legacy','48.2'])
p.add_argument('--backend',choices=['isolated_real_components'],required=True);p.add_argument('--observe-seconds',type=float,default=2.)
for name in ('with-mapping','fixture-inputs','exercise-lifecycle','inside-network-namespace'):p.add_argument('--'+name,action='store_true')
a=p.parse_args();planner=Planner(Registry.load(a.workspace));store=SessionStore(a.session_dir)
options=dict(with_mapping=a.with_mapping,fixture_inputs=a.fixture_inputs,exercise_lifecycle=a.exercise_lifecycle)
plan,relation=compile_stack(planner,a.mode,a.observe_seconds,**options)
if not a.inside_network_namespace:
    from washbot_debug_tests import isolation
    command=['sudo','-n','unshare','--net','--','/usr/bin/python3',isolation.__file__,
        '--workspace',str(a.workspace),'--mode',a.mode,'--seconds',str(a.observe_seconds),
        '--session-dir',str(a.session_dir),'--options',json.dumps(options)]
    os.execvp(command[0],command)
result=execute_stack(store,planner,plan,relation);print(json.dumps(result,indent=2,default=str))
raise SystemExit(0 if result['session']['result']=='STACK_PREPARATION_PARTIAL' else 2)
