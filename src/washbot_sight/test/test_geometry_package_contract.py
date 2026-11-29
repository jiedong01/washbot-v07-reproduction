from pathlib import Path
import subprocess


PACKAGE = Path(__file__).resolve().parents[1]


def test_default_configuration_blocks_unproven_real_geometry():
    text = (PACKAGE / 'config' / 'vision_geometry.yaml').read_text()
    assert 'depth_aligned_to_rgb: false' in text
    assert 'ground_plane_configured: false' in text


def test_source_has_no_motion_message_or_topic_publisher():
    source = '\n'.join(
        path.read_text(errors='replace')
        for path in (PACKAGE / 'washbot_sight' / 'geometry').glob('*.py'))
    assert 'geometry_msgs.msg import Twist' not in source
    assert "create_publisher(Twist" not in source
    assert '/cmd_vel_final' not in source.replace(
        "'/cmd_vel_final'", '').replace('"/cmd_vel_final"', '')


def test_actual_launch_starts_and_stops():
    completed = subprocess.run(
        ['timeout', '4s', 'ros2', 'launch', 'washbot_sight',
         'synthetic_geometry.launch.py'],
        capture_output=True,
        text=True,
        timeout=10,
    )
    output = completed.stdout + completed.stderr
    assert completed.returncode in (0, 124)
    assert 'vehicle_polygon_extractor' in output
    assert 'synthetic_geometry_source' in output
    assert 'base_driver' not in output
    assert 'motion_gate' not in output
