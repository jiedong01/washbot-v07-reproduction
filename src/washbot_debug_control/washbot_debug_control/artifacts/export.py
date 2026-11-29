"""Save actual map/posegraph files. No demo generation or unbound task completion."""
from dataclasses import asdict
import math
from pathlib import Path
from ..model import CheckResult,CheckStatus,ControlError,FailureCode
from .manager import ArtifactManager


def save_map_image(supervisor,prefix,ros,*,map_topic=None):
    """One owned native saver, using the existing export operation budget."""
    timeout=float(getattr(ros,'timeout',60.))
    if not math.isfinite(timeout) or not 0<timeout<=60:
        raise ValueError('Map save operation budget must be finite and at most 60 seconds')
    argv=['ros2','run','nav2_map_server','map_saver_cli','-f',str(prefix),
          '--ros-args','-p','save_map_timeout:='+str(timeout)]
    if map_topic:argv+=['-r','map:='+map_topic]
    supervisor.start('map_saver',argv)
    if supervisor.wait('map_saver',timeout=60)!=0:
        raise ControlError(FailureCode.ARTIFACT_INVALID,'Map saver failed')


class ArtifactExportRunner:
    def __init__(self,ros):self.ros=ros

    def __call__(self,data,context):
        session,supervisor=context['session'],context['supervisor']
        directory=Path(context['directory']);manager=ArtifactManager(directory,session.session_id,'auto')
        outcome='EXPORT_FAILED'
        try:
            graph=self.ros.graph()
            if '/slam_toolbox/serialize_map' not in graph['services'] or graph['topics'].get('/map',{}).get('publishers',0)!=1:
                raise ControlError(FailureCode.ARTIFACT_INVALID,'缺少唯一地图源或地图保存接口；不生成 demo')
            prefix=directory/'workbay_map'
            if any(prefix.with_suffix(s).exists() for s in ('.yaml','.pgm','.png','.posegraph','.data')):
                raise ValueError('Map prefix already exists')
            save_map_image(supervisor,prefix,self.ros,map_topic=data.get('map_topic'))
            image=next((prefix.with_suffix(s) for s in ('.pgm','.png') if prefix.with_suffix(s).is_file()),None)
            if image is None:raise ValueError('Map image missing')
            for path in (prefix.with_suffix('.yaml'),image):manager.register('map',path,'nav2_map_server/map_saver_cli')
            outcome='MAP_SAVED_ONLY'
            response=self.ros.call('/slam_toolbox/serialize_map','slam_toolbox/srv/SerializePoseGraph',{'filename':str(prefix)})
            if response.get('result')!=0:raise ValueError('SerializePoseGraph rejected')
            for suffix in ('.posegraph','.data'):
                path=prefix.with_suffix(suffix)
                if not path.is_file() or path.stat().st_size==0:raise ValueError('Incomplete posegraph output')
                manager.register('posegraph',path,'slam_toolbox/serialize_map')
            outcome='MAP_AND_POSEGRAPH_SAVED'
            return CheckResult('artifact_export',CheckStatus.PASS,outcome,
                {'outcome':outcome,'source_session':'UNKNOWN','navigation_ready':False,
                 'wheel_stops':'BLOCKED_UNVERIFIED_TASK_SOURCE','frame':'UNKNOWN'})
        except (ControlError,OSError,ValueError) as error:
            return CheckResult('artifact_export',CheckStatus.FAIL,str(error),{'outcome':'EXPORT_FAILED','partial_result':outcome})
        finally:session.artifacts=[asdict(item) for item in manager.artifacts]
