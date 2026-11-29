from pathlib import Path

ARTIFACT_TYPES = {"map", "posegraph", "vehicle_envelope", "wheel_stops", "log", "report", "calibration", "snapshot", "rtab_database", "semantic_cloud"}


def reference_path(root, source):
    path = Path(root) / "src" / source["package"] / source["path"]
    resolved = path.resolve()
    if not resolved.is_relative_to((Path(root) / "src").resolve()):
        raise ValueError("Reference escapes workspace src")
    return resolved
