"""Six product workflows; retained ROS component profiles are not public modes."""
import os
from pathlib import Path
import yaml
from ..model import ControlError, FailureCode


def safe_yaml(text):
    return yaml.load(text, Loader=getattr(yaml, 'CSafeLoader', yaml.SafeLoader))


def workspace_root(explicit=None):
    if explicit or os.environ.get('WASHBOT_DEBUG_WORKSPACE'):
        return Path(explicit or os.environ['WASHBOT_DEBUG_WORKSPACE']).resolve()
    for parent in Path(__file__).resolve().parents:
        if (parent/'src/washbot_debug_control/package.xml').is_file():return parent
    raise ControlError(FailureCode.CONFIG_ERROR,'Set --workspace or WASHBOT_DEBUG_WORKSPACE')


def config_directory():
    source=Path(__file__).resolve().parents[2]/'config'
    if source.is_dir():return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('washbot_debug_control'))/'config'


class Registry:
    def __init__(self,data,root):
        if data.get('schema_version')!=2:raise ValueError('Minimal V2 registry schema required')
        self.root,self.data=Path(root),data
        self.modes={e['id']:e for e in data['features']}
        if tuple(self.modes)!=('auto','manual','camera','rtab','logs','dual_bay') or len(data['features'])!=6:
            raise ValueError('Exactly six product workflows are required')

    @classmethod
    def load(cls,root=None,path=None):
        path=Path(path) if path else config_directory()/'registry.yaml'
        result=cls(safe_yaml(path.read_text()),workspace_root(root))
        return result

    def resolve(self,name):
        name=str(name)
        if name in self.modes:return self.modes[name]
        raise ControlError(FailureCode.CONFIG_ERROR,'Feature removed from delivery: '+name)
