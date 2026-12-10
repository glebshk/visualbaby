from glob import glob

from setuptools import find_packages, setup

package_name = "aufdeckung_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/data", glob("data/*.npz")),  # the real L2 pattern (l2_emulator)
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Drone Challenge Team",
    maintainer_email="team@example.com",
    description="ROS 2 wrapper around the aufdeckung coverage planner",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "mission = aufdeckung_ros.mission_node:main",
            "l2_emulator = aufdeckung_ros.l2_emulator:main",
            "doll_detector = aufdeckung_ros.doll_detector:main",
        ],
    },
)
