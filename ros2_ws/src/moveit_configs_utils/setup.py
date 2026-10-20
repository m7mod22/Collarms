from setuptools import setup, find_packages
import os
from glob import glob

package_name = "moveit_configs_utils"

setup(
    name=package_name,
    version="2.12.4",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "default_configs"), glob("default_configs/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="MoveIt",
    maintainer_email="moveit@example.com",
    description="MoveIt config utils",
    license="BSD",
)
