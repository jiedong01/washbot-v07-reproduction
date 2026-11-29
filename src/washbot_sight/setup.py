from setuptools import find_packages, setup

setup(
    name='washbot_sight',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'tagged_keyframe_node = washbot_sight.geometry.tagged_keyframe_node:main',
            'wheel_stop_node = washbot_sight.geometry.wheel_stop_node:main',
            'polygon_tf_node = washbot_sight.perception.polygon_tf_node:main',
            'export_vehicle_parts_cloud = washbot_sight.geometry.export_vehicle_parts_cloud:main',
        ],
    },
)
