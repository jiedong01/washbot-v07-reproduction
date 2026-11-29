from setuptools import setup
from glob import glob
import os

package_name = 'washbot_decision'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools', 'pyyaml'],
    zip_safe=True,
    maintainer='yuandong',
    maintainer_email='yuandong@example.com',
    description=(
        'WashBot decision layer for workbay mapping and supervised tasks.'
    ),
    license='BSD',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vehicle_geometry_follow_node = washbot_decision.vehicle_geometry_follow_node:main',
            'rect_patrol_node = washbot_decision.rect_patrol_node:main',
            'center_scan_odom_node = '
            'washbot_decision.center_scan_odom_node:main',
            'workbay_mapping_manager = '
            'washbot_decision.vehicle_lidar_follow_node:main',
            'vehicle_lidar_follow_node = '
            'washbot_decision.vehicle_lidar_follow_node:main',
            'rectangle_wheel_stop_node = '
            'washbot_decision.rectangle_wheel_stop_node:main',
            'debug_wheel_stop_modes = '
            'washbot_decision.debug_wheel_stop_modes:main',
            'follow_debug_motion_bridge = '
            'washbot_decision.follow_debug_motion_bridge:main',
            'nfc_tag_sim = washbot_decision.nfc_tag_sim_node:main',
            'protocol5_task_coordinator = '
            'washbot_decision.protocol5_task_coordinator:main',
            'camera_servo_cli = '
            'washbot_decision.camera_servo_client:main',
        ],
    },
)
