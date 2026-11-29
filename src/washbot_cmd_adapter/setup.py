from setuptools import find_packages, setup

package_name = 'washbot_cmd_adapter'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sunrise',
    maintainer_email='sunrise@example.com',
    description='Convert standard /cmd_vel Twist commands to washbot MotionCommand.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cmd_adapter_node = washbot_cmd_adapter.cmd_adapter_node:main',
        ],
    },
)
