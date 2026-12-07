from setuptools import setup
import os
from glob import glob

package_name = "go2_obstacles"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="tristan",
    maintainer_email="tristan@tristanjean.com",
    description="Lidar obstacles + front corridor for Go2",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "obstacle_node = go2_obstacles.obstacle_node:main",
        ],
    },
)
