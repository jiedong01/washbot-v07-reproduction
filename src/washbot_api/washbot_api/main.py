"""Console entry point for the WashBot API gateway."""

import argparse
import logging
from typing import Optional, Sequence

from .api_server import create_app
from .config import ApiConfig
from .mdns_service import MdnsService
from .ros_bridge import RosBridge
from .udp_discovery import UdpDiscoveryService


def main(argv: Optional[Sequence[str]] = None) -> None:
    """Run Uvicorn with the ROS bridge owned by FastAPI lifespan."""
    parser = argparse.ArgumentParser(description='Run the WashBot API gateway')
    parser.add_argument('--config', default=None, help='path to api.yaml')
    # ``ros2 launch`` appends ``--ros-args`` and remapping arguments to a
    # Python executable.  Keep application arguments separate while passing
    # the ROS arguments to rclpy instead of letting argparse reject them.
    args, ros_args = parser.parse_known_args(argv)
    config = ApiConfig.from_yaml(args.config)
    logging.basicConfig(
        level=getattr(logging, config.log_level.upper(), logging.INFO),
        format='%(asctime)s %(levelname)s %(name)s: %(message)s',
    )
    bridge = RosBridge(config, ros_args=ros_args)
    mdns = MdnsService(config)
    udp_discovery = UdpDiscoveryService(config)
    app = create_app(
        config,
        bridge=bridge,
        mdns=mdns,
        udp_discovery=udp_discovery,
    )

    import uvicorn

    uvicorn.run(
        app,
        host=config.host,
        port=config.port,
        log_level=config.log_level.lower(),
        lifespan='on',
    )


if __name__ == '__main__':  # pragma: no cover - exercised by ros2 run.
    main()
