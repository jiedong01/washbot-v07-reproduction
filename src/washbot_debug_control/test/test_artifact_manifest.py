from dataclasses import replace
from washbot_debug_control.artifacts.manager import ArtifactManager, validate_artifact, validate_binding


def test_unknown_frame_not_invented(tmp_path):
    path = tmp_path / "envelope.json"
    path.write_text('{"center": [1,2]}')
    artifact = ArtifactManager(tmp_path, "session-a", "48.1").register("vehicle_envelope", path, "perception", frame_id="map")
    assert artifact.frame_id == "UNKNOWN" and not artifact.valid
    assert "FRAME_CONTRACT_UNKNOWN_OR_MISMATCH" in validate_binding([artifact])


def test_hash_and_session_validation(tmp_path):
    path = tmp_path / "map.yaml"
    path.write_text("image: map.pgm")
    artifact = ArtifactManager(tmp_path, "a", "48.3").register("map", path, "map_saver")
    assert validate_artifact(artifact, "a") == ["FRAME_OR_ACQUISITION_UNKNOWN"]
    assert artifact.frame_id == "UNKNOWN" and not artifact.valid
    path.write_text("changed")
    assert "HASH_MISMATCH" in validate_artifact(artifact, "a")
    assert "SESSION_MISMATCH" in validate_artifact(artifact, "b")
    assert "CROSS_SESSION_ARTIFACTS" in validate_binding([artifact, replace(artifact, session_id="b")])


def test_external_file_not_assumed_session_output(tmp_path):
    path = tmp_path / "external.yaml"
    path.write_text("data")
    manager = ArtifactManager(tmp_path / "session", "a", "49")
    artifact = manager.register("wheel_stops", path, "import", "map", frame_proof="test producer header")
    assert not artifact.valid and artifact.provenance == "external_unbound"


def test_frame_requires_actual_file_evidence(tmp_path):
    path = tmp_path / "wheels.json"
    path.write_text('{"header":{"frame_id":"odom"},"poses":[]}', encoding="utf-8")
    manager = ArtifactManager(tmp_path, "a", "48.1")
    artifact = manager.register("wheel_stops", path, "test", "odom", frame_proof="header.frame_id")
    assert artifact.valid and artifact.frame_id == "odom"
    changed = manager.register("wheel_stops", path, "test", "map", frame_proof="header.frame_id")
    assert not changed.valid and changed.frame_id == "UNKNOWN"
