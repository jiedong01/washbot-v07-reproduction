"""Field acceptance is additive; strict cloud freeze remains unchanged."""
import importlib.util
import hashlib
import json
import subprocess
from pathlib import Path
import pytest


def module(root):
    spec=importlib.util.spec_from_file_location('field_delta',root/'tools/debug_control_plane_baseline/verify_field_delta.py')
    result=importlib.util.module_from_spec(spec);spec.loader.exec_module(result)
    return result


def test_exact_authorized_field_integrity(root, request):
    if not request.config.getoption('--field-integrity'):
        pytest.skip('Explicit field-only acceptance; cloud freeze tested independently')
    report=module(root).verify(root,require_field=True)
    assert report['cloud_file_count']==597
    assert report['cloud_manifest_sha256']=='33e6b419361cf063b3d656318dc97bf6034a1c3e12797aa29cb4a976afdd40e8'
    assert report['field_delta_integrity']=='KNOWN_AUTHORIZED_FIELD_DELTA'
    assert report['unreviewed_changes']==[]
    assert set(report['reviewed_field_differences'])=={
        'src/washbot_api/package.xml',
        'src/washbot_base_driver/CMakeLists.txt',
        'src/washbot_base_driver/include/washbot_base_driver/protocol5.hpp',
        'src/washbot_base_driver/include/washbot_base_driver/protocol5_mode_state.hpp',
        'src/washbot_base_driver/include/washbot_base_driver/protocol5_runtime.hpp',
        'src/washbot_base_driver/include/washbot_base_driver/protocol_profile.hpp',
        'src/washbot_base_driver/launch/base_driver.launch.py',
        'src/washbot_base_driver/package.xml',
        'src/washbot_base_driver/tools/fake_mcu_protocol4.py',
        'src/washbot_base_driver/tools/protocol44_network_fault_proxy.py',
        'src/washbot_base_driver/tools/protocol5_imu_axis_calibration.py',
        'src/washbot_base_driver/tools/protocol5_imu_covariance_calibration.py',
        'src/washbot_base_driver/tools/protocol5_loopback.py',
        'src/washbot_base_driver/tools/protocol5_spray_check.py',
        'src/washbot_base_driver/src/base_driver_node.cpp',
        'src/washbot_base_driver/src/protocol5.cpp',
        'src/washbot_base_driver/src/protocol5_mode_state.cpp',
        'src/washbot_base_driver/src/protocol5_runtime.cpp',
        'src/washbot_base_driver/test/test_protocol5_mode_state.cpp',
        'src/washbot_base_driver/test/test_protocol5_runtime.cpp',
        'src/washbot_bringup/launch/washbot_navigation.launch.py',
        'src/washbot_bringup/package.xml',
        'src/washbot_bringup/test/test_motion_gate.py',
        'src/washbot_bringup/washbot_bringup/motion_gate.py',
        'src/washbot_bringup/washbot_bringup/motion_gate_node.py',
        'src/washbot_mapping/launch/rtabmap_mapping.launch.py',
        'src/washbot_msgs/CMakeLists.txt',
        'src/washbot_sight/CMakeLists.txt',
        'src/washbot_sight/config/oak_usb2_rgbd.yaml',
        'src/washbot_sight/washbot_sight/geometry/oak_usb2_rgbd_node.py',
    }
    assert all(row['actual']==row['expected'] for row in report['field_exact_checks'].values())


@pytest.mark.parametrize('name',[
    'src/washbot_sight/washbot_sight/geometry/oak_usb2_rgbd_node.py',
    'src/washbot_base_driver/include/washbot_base_driver/protocol5_runtime.hpp',
    'src/washbot_base_driver/src/base_driver_node.cpp',
    'src/washbot_base_driver/src/protocol5_runtime.cpp',
    'src/washbot_base_driver/test/test_protocol5_runtime.cpp',
])
def test_field_checker_rejects_new_and_reverted_differences(root,tmp_path,monkeypatch,name):
    tool=module(root)
    frozen=json.loads((root/'tools/debug_control_plane_baseline/frozen_surface_sha256.json').read_text())
    field=json.loads((root/'src/washbot_debug_control/config/field_baseline.json').read_text())
    # Tiny fixture retains the exact reviewed manifest, never a wildcard allowlist.
    for file in ['tools/debug_control_plane_baseline/frozen_surface_sha256.json',
                 'src/washbot_debug_control/config/field_baseline.json']:
        target=tmp_path/file;target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes((root/file).read_bytes())
    (tmp_path/'debug.sh').write_bytes((root/'debug.sh').read_bytes())
    launcher=Path('src/washbot_debug_control/scripts/debug-v2')
    (tmp_path/launcher).parent.mkdir(parents=True,exist_ok=True)
    (tmp_path/launcher).write_bytes((root/launcher).read_bytes())
    for file in field['files']:
        target=tmp_path/file;target.parent.mkdir(parents=True,exist_ok=True)
        target.write_bytes((root/file).read_bytes())
    monkeypatch.setattr(tool,'frozen_changes',lambda *args:[])
    monkeypatch.setattr(tool,'historical_bash_audit',lambda *args:{'status':'FIXTURE_HISTORY_SEPARATELY_TESTED'})
    (tmp_path/name).write_text('unauthorized change\n')
    report=tool.verify(tmp_path,require_field=True)
    assert name in report['unreviewed_changes']
    assert report['field_delta_integrity']=='UNAUTHORIZED_ALGORITHM_CHANGE'
    # Reverting to the clean historical cloud bytes must not silently drop a
    # reviewed field increment, even though the strict cloud hash would match.
    historical=subprocess.check_output(['git','-C',str(root),'show',
        '4b88a768d4c1714c5b07d55e5388e8d8b9837f32:'+name])
    assert hashlib.sha256(historical).hexdigest()==frozen['files'][name]
    (tmp_path/name).write_bytes(historical)
    assert name in tool.verify(tmp_path,require_field=True)['unreviewed_changes']
    # A missing reviewed field extension is also an error, even with no cloud delta.
    (tmp_path/name).unlink()
    assert name in tool.verify(tmp_path,require_field=True)['unreviewed_changes']



@pytest.mark.parametrize('name', [
    'src/washbot_debug_control/config/manual_heading.yaml',
    'src/washbot_debug_control/washbot_debug_control/manual_ros_bridge.py',
    'src/washbot_debug_control/washbot_debug_control/manual_web_server.py',
    'src/washbot_debug_control/washbot_debug_control/web/controller.js',
    'src/washbot_base_driver/include/washbot_base_driver/protocol5_heading_owner.hpp',
    'tools/debug_control_plane_baseline/minimal_verify.py',
    'src/washbot_debug_control/test/manual_web_sim_harness.py',
])
def test_field_checker_protects_p5_web_runtime(root, tmp_path, monkeypatch, name):
    tool = module(root)
    field = json.loads((root / 'src/washbot_debug_control/config/field_baseline.json').read_text())
    assert name in field['files']
    for file in ('tools/debug_control_plane_baseline/frozen_surface_sha256.json',
                 'src/washbot_debug_control/config/field_baseline.json', 'debug.sh',
                 'src/washbot_debug_control/scripts/debug-v2', *field['files']):
        target = tmp_path / file
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes((root / file).read_bytes())
    monkeypatch.setattr(tool, 'frozen_changes', lambda *_args: [])
    monkeypatch.setattr(tool, 'historical_bash_audit', lambda *_args: {'status': 'SEPARATE'})
    (tmp_path / name).write_bytes(b'unauthorized replacement')
    report = tool.verify(tmp_path, require_field=True)
    assert name in report['unreviewed_changes']
    assert report['field_delta_integrity'] == 'UNAUTHORIZED_ALGORITHM_CHANGE'
    (tmp_path / name).unlink()
    assert name in tool.verify(tmp_path, require_field=True)['unreviewed_changes']
