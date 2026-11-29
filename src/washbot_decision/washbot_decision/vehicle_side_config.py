"""Shared VehicleSidePolicy parameter source (also generates the C++ constants)."""
import json
from pathlib import Path
def _load():
    for parent in Path(__file__).resolve().parents:
        p=parent/'washbot_mode48_interfaces/config/vehicle_side_policy.json'
        if p.is_file():return json.loads(p.read_text())
    from ament_index_python.packages import get_package_share_directory
    return json.loads((Path(get_package_share_directory('washbot_mode48_interfaces'))/'config/vehicle_side_policy.json').read_text())
CONFIG=_load()
