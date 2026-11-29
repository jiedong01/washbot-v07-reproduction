from setuptools import setup
from glob import glob
import os

package_name = 'washbot_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sunrise',
    maintainer_email='sunrise@example.com',
    description='Bringup package for washbot lidar, static tf and slam configuration',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cmd_vel_arbiter = washbot_bringup.cmd_vel_arbiter:main',
            'mapping_artifacts = washbot_bringup.mapping_artifacts:main',
            'motion_gate = washbot_bringup.motion_gate_node:main',
            'scan_fov_stitch = washbot_bringup.scan_fov_stitch:main',
        ],
    },
)
