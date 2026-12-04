from setuptools import setup
import os
from glob import glob

package_name = "go2_pick"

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
    description="Go2 approach + D1 pick sequence",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "approach_pick = go2_pick.approach_pick:main",
            "speed_ladder_test = go2_pick.speed_ladder_test:main",
        ],
    },
)
