from setuptools import find_packages, setup
from glob import glob
import os

package_name = "molo_live_viz"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/web", glob("molo_live_viz/web/*.html")),
    ],
    package_data={"molo_live_viz": ["web/*.html"]},
    include_package_data=True,
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="molo",
    maintainer_email="todo@todo.todo",
    description="Live browser plots for molo controller telemetry",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "live_bridge = molo_live_viz.live_bridge:main",
        ],
    },
)
