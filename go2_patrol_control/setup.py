from setuptools import setup
import os
from glob import glob

package_name = 'go2_patrol_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tristan',
    maintainer_email='tristan@tristanjean.com',
    description='Follow GUI patrol paths on the Unitree Go2 (ROS 2 Foxy)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'path_follower = go2_patrol_control.path_follower:main',
        ],
    },
)
