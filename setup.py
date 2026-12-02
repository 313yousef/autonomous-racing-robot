import os
from glob import glob

from setuptools import find_packages, setup

package_name = "racing_gap_follower"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["sim", "test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="yusef",
    maintainer_email="you@example.com",
    description="LiDAR-only autonomous racing (disparity-extended Follow-the-Gap)",
    license="MIT",
    entry_points={
        "console_scripts": [
            "gap_follower = racing_gap_follower.gap_follower:main",
        ],
    },
)
