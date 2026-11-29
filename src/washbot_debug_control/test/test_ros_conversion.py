from collections import OrderedDict
import yaml
from washbot_debug_control.readiness.ros import plain_message, observe_runtime
from washbot_debug_control.model import CheckStatus


def test_humble_nested_ordered_message_is_yaml_serializable():
    original=OrderedDict(header=OrderedDict(stamp=OrderedDict(sec=0,nanosec=0),frame_id='map'),poses=[OrderedDict(position=OrderedDict(x=1.))])
    result=plain_message(original)
    assert yaml.safe_load(yaml.safe_dump(result))==original
    assert type(result['header']) is dict
    assert type(result['poses'][0]) is dict


def test_missing_requested_ros_interface_is_not_readiness_pass():
    class Broken:
        def __enter__(self): raise ImportError('requested message unavailable')
        def __exit__(self,*args): pass
    result=observe_runtime({},Broken)
    assert result.status==CheckStatus.SKIP and 'NOT_AVAILABLE' in result.reason
