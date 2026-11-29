from glob import glob
from setuptools import find_packages, setup

setup(name="washbot_debug_control", version="0.1.0", packages=find_packages(include=['washbot_debug_control','washbot_debug_control.*']),
      data_files=[("share/ament_index/resource_index/packages", ["resource/washbot_debug_control"]),
                  ("share/washbot_debug_control", ["package.xml"]),
                  ("share/washbot_debug_control/config", glob("config/*.yaml") + glob("config/*.json") + glob("config/*.xml"))],
      package_data={'washbot_debug_control': ['web/*.html', 'web/*.css', 'web/*.js', 'web/*.svg']},
      install_requires=["setuptools", "PyYAML", "websockets>=13,<16"], python_requires=">=3.10", zip_safe=False,
      tests_require=["pytest"],
      maintainer="Washbot maintainers", maintainer_email="maintainers@example.com",
      description="Six Washbot workflows with owned ROS sessions", license="Apache-2.0",
      entry_points={"console_scripts": ["washbot-debug = washbot_debug_control.cli:main"]})
