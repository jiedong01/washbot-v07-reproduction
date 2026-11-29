"""Configuration for the WashBot product API gateway."""

from dataclasses import dataclass
import os
from pathlib import Path
from typing import Any, Mapping, Optional

import yaml


DEFAULT_CONFIG_PATH = (
    Path(__file__).resolve().parents[1] / 'config' / 'api.yaml'
)


@dataclass(frozen=True)
class ApiConfig:
    """Runtime configuration shared by HTTP, ROS and mDNS layers."""

    host: str = '0.0.0.0'
    port: int = 8000
    robot_id: str = 'washbot-001'
    robot_name: str = 'WashBot'
    state_hz: float = 1.0
    ros_command_timeout_s: float = 3.0
    robot_state_topic: str = '/robot/state'
    mdns_enabled: bool = True
    mdns_service_type: str = '_washbot._tcp.local.'
    mdns_service_name: Optional[str] = None
    udp_discovery_enabled: bool = True
    udp_discovery_port: int = 37020
    udp_discovery_throttle_s: float = 0.2
    log_level: str = 'info'

    def __post_init__(self) -> None:
        if not self.host:
            raise ValueError('host must not be empty')
        if not 1 <= int(self.port) <= 65535:
            raise ValueError('port must be between 1 and 65535')
        if float(self.state_hz) <= 0.0:
            raise ValueError('state_hz must be greater than zero')
        if float(self.ros_command_timeout_s) <= 0.0:
            raise ValueError('ros_command_timeout_s must be greater than zero')
        if not self.mdns_service_type.endswith('.local.'):
            raise ValueError(
                'mdns_service_type must be a .local. service type'
            )
        if not 1 <= int(self.udp_discovery_port) <= 65535:
            raise ValueError(
                'udp_discovery_port must be between 1 and 65535'
            )
        if float(self.udp_discovery_throttle_s) <= 0.0:
            raise ValueError(
                'udp_discovery_throttle_s must be greater than zero'
            )

    @classmethod
    def from_yaml(
        cls, path: Optional[os.PathLike[str] | str] = None
    ) -> 'ApiConfig':
        """Load configuration from YAML, applying environment overrides."""
        config_path = Path(
            path or os.environ.get('WASHBOT_API_CONFIG', DEFAULT_CONFIG_PATH)
        )
        values: dict[str, Any] = {}
        if config_path.is_file():
            with config_path.open('r', encoding='utf-8') as stream:
                loaded = yaml.safe_load(stream) or {}
            if isinstance(loaded, Mapping):
                values.update(dict(loaded))

        env_values: dict[str, Any] = {
            'host': os.environ.get('WASHBOT_API_HOST'),
            'port': os.environ.get('WASHBOT_API_PORT'),
            'robot_id': os.environ.get('WASHBOT_ROBOT_ID'),
            'robot_name': os.environ.get('WASHBOT_ROBOT_NAME'),
            'state_hz': os.environ.get('WASHBOT_API_STATE_HZ'),
            'ros_command_timeout_s': os.environ.get(
                'WASHBOT_API_COMMAND_TIMEOUT_S'
            ),
            'robot_state_topic': os.environ.get('WASHBOT_ROBOT_STATE_TOPIC'),
            'mdns_enabled': os.environ.get('WASHBOT_API_MDNS_ENABLED'),
            'mdns_service_type': os.environ.get(
                'WASHBOT_API_MDNS_SERVICE_TYPE'
            ),
            'mdns_service_name': os.environ.get(
                'WASHBOT_API_MDNS_SERVICE_NAME'
            ),
            'udp_discovery_enabled': os.environ.get(
                'WASHBOT_API_UDP_DISCOVERY_ENABLED'
            ),
            'udp_discovery_port': os.environ.get(
                'WASHBOT_API_UDP_DISCOVERY_PORT'
            ),
            'udp_discovery_throttle_s': os.environ.get(
                'WASHBOT_API_UDP_DISCOVERY_THROTTLE_S'
            ),
            'log_level': os.environ.get('WASHBOT_API_LOG_LEVEL'),
        }
        for key, value in env_values.items():
            if value is not None:
                values[key] = value

        def as_bool(value: Any) -> bool:
            if isinstance(value, bool):
                return value
            return str(value).strip().lower() in {'1', 'true', 'yes', 'on'}

        conversions = {
            'port': int,
            'state_hz': float,
            'ros_command_timeout_s': float,
            'mdns_enabled': as_bool,
            'udp_discovery_enabled': as_bool,
            'udp_discovery_port': int,
            'udp_discovery_throttle_s': float,
        }
        for key, converter in conversions.items():
            if key in values:
                values[key] = converter(values[key])
        return cls(
            **{
                key: value
                for key, value in values.items()
                if value is not None
            }
        )
