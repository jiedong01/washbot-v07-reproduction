from glob import glob
from pathlib import Path
from setuptools import find_packages, setup

package_name = "washbot_vehicle_detector"
data = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml", "README.md", "HANDOVER.md", "DEPLOYMENT_REPORT.md", "LICENSE"]),
]
for folder in ("models", "config", "launch", "scripts", "tools", "test", "evidence", "samples"):
    for directory in [Path(folder)] + sorted(
            p for p in Path(folder).rglob("*")
            if p.is_dir() and not {"__pycache__", ".pytest_cache"}.intersection(p.parts)):
        files = [str(p) for p in directory.glob("*") if p.is_file() and "__pycache__" not in p.parts]
        if files:
            data.append(("share/" + package_name + "/" + str(directory), files))

setup(
    name=package_name, version="0.1.0", packages=find_packages(exclude=["test", "tools"]),
    data_files=data, install_requires=["setuptools"], zip_safe=False,
    maintainer="WashBot", maintainer_email="washbot@example.invalid",
    description="On-demand channel-pruned W8A16 vehicle detection on RDK X5 BPU",
    license="GPL-3.0-only",
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": [
        "vehicle_detector = washbot_vehicle_detector.node:main",
    ]},
)
