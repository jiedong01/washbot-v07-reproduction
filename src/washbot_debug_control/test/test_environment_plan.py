import pytest
from washbot_debug_control.environment import EnvironmentPlan
from washbot_debug_control.model import ControlError


def test_candidate_workspace_without_production_overlay(root):
    p=EnvironmentPlan.build(root,'manual',{})
    assert p.sources[-1]==str(root/'install_v2/local_setup.bash')
    assert p.overrides['ROS_DOMAIN_ID']=='0'
    assert p.overrides['ROS_LOCALHOST_ONLY']=='0'
    with pytest.raises(ControlError):EnvironmentPlan.build(root,'rtab',{'WASHBOT_V2_CANDIDATE_PREFIX':'/other/install'})


def test_bootstrap_passes_paths_as_argv_not_shell_code(root):
    p=EnvironmentPlan.build(root,'rtab',{})
    command=p.bootstrap(['tool','$(false)'])
    assert command[-1]=='$(false)' and command[-2]=='tool'
    assert '$(false)' not in command[4]


@pytest.mark.parametrize('values',[{'ROS_DOMAIN_ID':'bad'},{'ROS_LOCALHOST_ONLY':'bad'},{'ROS_DISTRO':'jazzy'}])
def test_invalid_environment_rejected(root,values):
    with pytest.raises(ControlError):EnvironmentPlan.build(root,'camera',values)
