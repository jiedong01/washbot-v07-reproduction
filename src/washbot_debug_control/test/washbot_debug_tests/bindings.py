"""Small typed configuration resolver. No shell parsing, execution or fallback."""
import ast
from pathlib import Path
from washbot_debug_control.model import ControlError, FailureCode


def failure(reason):
    return ControlError(FailureCode.CONFIG_ERROR, 'DYNAMIC_RESOLUTION_REQUIRED: '+reason)


def argument_default(root, spec):
    path = (Path(root)/spec['path']).resolve()
    if not path.is_relative_to((Path(root)/'src').resolve()):
        raise failure('argument source escapes workspace')
    try:
        text = path.read_text(encoding='utf-8')
        tree = ast.parse(text)
    except (OSError, SyntaxError) as error:
        raise failure('argument source unavailable: '+str(path)) from error
    found=[]
    for node in ast.walk(tree):
        if not isinstance(node,ast.Call) or not isinstance(node.func,ast.Attribute) or node.func.attr!='add_argument':continue
        if not any(isinstance(arg,ast.Constant) and arg.value==spec['flag'] for arg in node.args):continue
        default=next((arg.value for arg in node.keywords if arg.arg=='default'),None)
        if not isinstance(default,ast.Constant):raise failure('nonliteral argparse default: '+spec['flag'])
        found.append((default.value,ast.get_source_segment(text,default)))
    if len(found)!=1:raise failure('missing/ambiguous argparse default: '+spec['flag'])
    value,spelling=found[0]
    if spec.get('format')=='g':return format(float(value),'g')
    return str(value) if isinstance(value,str) else spelling


def resolve(value, data, root, environment=None, parameters=None, active=()):
    env={} if environment is None else environment
    params={} if parameters is None else parameters
    if isinstance(value,str):return value
    if not isinstance(value,dict):raise failure('invalid typed configuration')
    if set(value)=={'concat'}:
        return ''.join(resolve(v,data,root,env,params,active) for v in value['concat'])
    if set(value)=={'workspace'} and value['workspace'] is True:return str(root)
    if set(value)=={'environment','default'}:
        result=env.get(value['environment'])
        if result:
            # Values remain literal argv bytes and are never evaluated as code.
            if '$' in str(result) or '`' in str(result):raise failure('nonliteral environment value')
            return str(result)
        return resolve(value['default'],data,root,env,params,active)
    if set(value)=={'reviewed_file'}:
        spec=value['reviewed_file'];path=(Path(root)/spec['path']).resolve()
        if not path.is_relative_to((Path(root)/'src').resolve()):
            raise failure('program source escapes workspace')
        override=env.get(spec.get('environment'))
        if override and Path(override).expanduser().resolve()!=path:
            raise ValueError('Unreviewed program override: '+str(spec.get('environment')))
        if not path.is_file():raise failure('reviewed program unavailable: '+str(path))
        return str(path)
    if set(value)=={'port'}:
        from washbot_debug_control.inputs import InputSpec, InputType, parse_value
        result=resolve(value['port'],data,root,env,params,active)
        return str(parse_value(InputSpec('UDP port',InputType.INTEGER,minimum=1,maximum=65535),result))
    if set(value)=={'session_output'}:
        name=value['session_output']
        if not isinstance(name,str) or Path(name).name!=name or name in ('','.','..'):
            raise ValueError('Invalid session output basename')
        return '{session}/'+name
    if set(value)=={'python_argument_default'}:return argument_default(root,value['python_argument_default'])
    for kind,owner in [('scalar',data.get('source_scalars',{})),('parameter',params)]:
        if set(value)=={kind}:
            key=value[kind];identity=(kind,key)
            if identity in active or key not in owner:raise failure('missing/cyclic '+kind+': '+key)
            return resolve(owner[key],data,root,env,params,(*active,identity))
    if set(value)=={'binding'}:
        path=value['binding']; identity=('binding',path)
        if identity in active:raise failure('cyclic binding')
        current=data
        try:
            for key in path.split('.'):current=current[key]
        except (KeyError,TypeError) as error:raise failure('missing binding: '+path) from error
        return resolve(current,data,root,env,params,(*active,identity))
    if 'dynamic' in value:raise failure(value['dynamic'])
    raise failure('unsupported configuration operation: '+','.join(value))


def symbolic(value):
    """Unresolved display tokens only; these never confer execution permission."""
    if isinstance(value,str):return value
    if set(value)=={'parameter'}:return '${'+value['parameter']+'}'
    if set(value)=={'concat'}:return ''.join(symbolic(v) for v in value['concat'])
    raise failure('command template requires review')


def command(data, root, handler, array, environment=None, bindings=None, *, symbolic_only=False):
    key=handler+'.'+array
    try:spec=data['commands'][key]
    except KeyError as error:raise failure('missing reviewed command: '+key) from error
    if symbolic_only:return [symbolic(v) for v in spec['argv']],[]
    params=dict(spec['parameters'])
    params.update({k:str(v).lower() if isinstance(v,bool) else str(v) for k,v in (bindings or {}).items()})
    argv,missing=[],[]
    for node in spec['argv']:
        try:argv.append(resolve(node,data,root,environment,params))
        except ControlError:
            raw=symbolic(node)
            argv.append(raw)
            import re
            missing.extend(re.findall(r'\$\{([^}]+)\}',raw))
            if not missing:raise
    return argv,sorted(set(missing))
