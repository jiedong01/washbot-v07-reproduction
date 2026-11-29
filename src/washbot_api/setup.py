from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'washbot_api'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    scripts=['scripts/washbot_api'],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'docs'),
            glob('docs/*.md'),
        ),
    ],
    install_requires=['setuptools', 'pyyaml'],
    zip_safe=True,
    maintainer='WashBot Project',
    maintainer_email='yuandong@example.com',
    description='FastAPI/rclpy product API gateway for WashBot.',
    license='Apache-2.0',
    tests_require=['pytest'],
)
